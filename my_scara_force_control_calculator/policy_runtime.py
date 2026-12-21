"""学習済みポリシー (SmolVLA) の読み込み・推論と、アクションチャンクの再生 (ROS 非依存)."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Optional

import numpy as np

IMAGE_KEY = 'observation.images.wrist'


class ChunkPlayer:
    """アクションチャンク (N, D) を時刻で引く.

    k 番目の行は 時刻 t0 + k / fps の参照 (t0 = 推論に使った画像の撮影時刻)。学習データでも
    action[0] は画像と同時刻の参照なので、推論にかかった時間の分は自動的に読み飛ばされる。
    新しいチャンクが来たら、blend_time かけて前のチャンクから切り替える。
    """

    def __init__(self, fps: float, blend_time: float):
        self.fps = float(fps)
        self.blend_time = float(blend_time)
        self.clear()

    def clear(self):
        self._cur = None           # (t0, actions)
        self._prev = None
        self._switch = 0.0

    @property
    def start(self) -> Optional[float]:
        return None if self._cur is None else self._cur[0]

    def add(self, t0: float, actions: np.ndarray, now: float):
        self._prev, self._cur, self._switch = self._cur, (t0, np.asarray(actions, float)), now

    def _at(self, chunk, t: float) -> np.ndarray:
        t0, a = chunk
        i = float(np.clip((t - t0) * self.fps, 0, len(a) - 1))
        k = min(int(i), len(a) - 2) if len(a) > 1 else 0
        return a[k] if len(a) == 1 else a[k] + (i - k) * (a[k + 1] - a[k])

    def sample(self, t: float) -> Optional[np.ndarray]:
        """時刻 t の参照. チャンクがない / 使い切ったら None."""
        if self._cur is None or (t - self._cur[0]) * self.fps > len(self._cur[1]) - 1:
            return None
        v = self._at(self._cur, t)
        if self._prev is not None:
            w = (t - self._switch) / self.blend_time if self.blend_time > 0 else 1.0
            if w >= 1.0:
                self._prev = None
            else:
                w = max(0.0, w)
                v = (1.0 - w) * self._at(self._prev, t) + w * v
        return v


class PolicyRunner:
    """lerobot のチェックポイント (pretrained_model/) を読み、1 回の観測からチャンクを出す."""

    def __init__(self, path: str, device: str = 'cuda:0'):
        self.path = Path(path).expanduser()
        if (self.path / 'pretrained_model').is_dir():
            self.path = self.path / 'pretrained_model'
        if not (self.path / 'config.json').is_file():
            raise FileNotFoundError(f'チェックポイントがありません: {self.path}/config.json')
        # ローカルにあるものだけで動かす (VLM の設定・トークナイザは ~/.cache/huggingface から)
        os.environ.setdefault('HF_HUB_OFFLINE', '1')
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors
        if device.startswith('cuda') and not torch.cuda.is_available():
            raise RuntimeError('CUDA が使えません (nvidia-smi と torch.cuda.is_available() を確認)')
        self._torch = torch
        self.device = device
        cfg = PreTrainedConfig.from_pretrained(str(self.path))
        cfg.device = device
        self._policy = get_policy_class(cfg.type).from_pretrained(str(self.path), config=cfg)
        self._policy.to(device).eval()
        self._pre, self._post = make_pre_post_processors(
            cfg, str(self.path), preprocessor_overrides={'device_processor': {'device': device}})
        self.type = cfg.type
        self.chunk_size = int(cfg.chunk_size)
        self.state_min, self.state_max = self._range('observation.state')
        self.action_min, self.action_max = self._range('action')

    def _range(self, key):
        """学習データでの最小・最大 (正規化の統計に入っている)."""
        from safetensors import safe_open
        for f in sorted(self.path.glob('policy_preprocessor_step_*_normalizer_processor.safetensors')):
            with safe_open(str(f), 'np') as s:
                if f'{key}.min' in s.keys():
                    return (s.get_tensor(f'{key}.min').astype(float).reshape(-1),
                            s.get_tensor(f'{key}.max').astype(float).reshape(-1))
        raise RuntimeError(f'正規化の統計に {key} がありません: {self.path}')

    def infer(self, rgb: np.ndarray, state: np.ndarray, task: str) -> np.ndarray:
        """rgb (H, W, 3) uint8, state (4,) [rad] -> 参照関節角のチャンク (N, 4) [rad]."""
        torch = self._torch
        img = torch.from_numpy(np.ascontiguousarray(rgb)).permute(2, 0, 1).float() / 255.0
        with torch.inference_mode():
            batch = self._pre({
                'observation.state': torch.from_numpy(np.asarray(state, dtype=np.float32)),
                IMAGE_KEY: img, 'task': task})
            out = self._post(self._policy.predict_action_chunk(batch))
        return out[0].float().cpu().numpy().astype(float)
