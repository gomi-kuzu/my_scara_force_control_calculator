# 運動学とアドミッタンス制御のアルゴリズム

このパッケージで手先の指令を関節角に変換するまでの計算をまとめる。
実装は次の 3 ファイル。

| ファイル | 内容 |
|---|---|
| [kinematics.py](../my_scara_force_control_calculator/kinematics.py) | 順運動学・逆運動学・ヤコビアン |
| [admittance.py](../my_scara_force_control_calculator/admittance.py) | アドミッタンスの離散化 |
| [cartesian_controller_node.py](../my_scara_force_control_calculator/cartesian_controller_node.py) | 1 周期の処理 (指令の積分、IK、制限) |

---

## 1. ロボットのモデル

### 1.1 構造

J1〜J3 は鉛直軸まわりの回転で、手先の水平位置 $`(x, y)`$ と向き $`\phi`$ (yaw) を決める。
J4 は水平軸まわりのチルトで、手先 (tool0) は J4 の回転軸上にあるため手先の位置は変えない。
Z 方向 (高さ) には動けない。

したがって手先の状態は $`\boldsymbol{x} = (x,\ y,\ \phi)^\top`$ の 3 自由度で表し、
J1〜J3 の 3 関節 $`\boldsymbol{q} = (q_1, q_2, q_3)^\top`$ と 1 対 1 に対応する。J4 は独立に扱う。

### 1.2 URDF から読み取る量

関節 $`i`$ について、URDF の `<origin>` と `<axis>` から次を読む。

| 記号 | 意味 | このロボットの値 |
|---|---|---|
| $`\boldsymbol{o}_i \in \mathbb{R}^2`$ | 関節 $`i`$ の origin の xy (親リンク座標) | $`\boldsymbol{o}_1 = (0, 0)`$, $`\boldsymbol{o}_2 = (65.07, 0)`$ mm, $`\boldsymbol{o}_3 = (90, 0)`$ mm, $`\boldsymbol{o}_4 = (40.68, 6.55)`$ mm |
| $`\psi_i`$ | origin の yaw | $`\psi_1 = 0`$, $`\psi_2 = +\pi/4`$, $`\psi_3 = -\pi/4`$ |
| $`s_i \in \lbrace +1, -1 \rbrace`$ | 回転軸の z 成分の符号 | $`s_1 = -1`$, $`s_2 = +1`$, $`s_3 = -1`$ |

J1〜J3 の origin に roll / pitch がないこと、回転軸が鉛直であることは読み込み時に確認している。

---

## 2. 順運動学 (FK)

2 次元の回転行列を

```math
R(\alpha) = \begin{pmatrix} \cos\alpha & -\sin\alpha \\ \sin\alpha & \cos\alpha \end{pmatrix}
```

とする。各リンクの水平面内の向き (heading) は、origin の yaw と関節角を順に足したもの:

```math
\begin{aligned}
\alpha_1 &= \psi_1 + s_1 q_1 \\
\alpha_2 &= \alpha_1 + \psi_2 + s_2 q_2 \\
\alpha_3 &= \alpha_2 + \psi_3 + s_3 q_3
\end{aligned}
```

手先の位置と向きは

```math
\begin{pmatrix} x \\ y \end{pmatrix}
= \boldsymbol{o}_1 + R(\alpha_1)\,\boldsymbol{o}_2 + R(\alpha_2)\,\boldsymbol{o}_3 + R(\alpha_3)\,\boldsymbol{o}_4,
\qquad
\phi = \alpha_3
```

### 2.1 手先の 3 次元姿勢

外力を tool0 座標からベース座標に変換するために、tool0 の 3 次元の姿勢も使う。

```math
R_\text{tool} = R_z(\alpha_3)\; R_\text{rpy}(\text{J4 origin})\; \mathrm{Rot}(\boldsymbol{a}_4,\ q_4)\; R_\text{rpy}(\text{tool\_joint origin})
```

$`R_\text{rpy}`$ は URDF の rpy ($`R_z(y) R_y(p) R_x(r)`$)、$`\mathrm{Rot}(\boldsymbol{a}, \theta)`$ は軸 $`\boldsymbol{a}`$ まわりの回転 (ロドリゲスの公式)。

このロボットでは $`q_4 = 0`$ のとき tool0 の $`+y`$ 軸が link3 の向き ($`\alpha_3`$ 方向) を向く。
したがって tool0 の $`-y`$ 方向の力は、link3 の付け根側 (アームの根元方向) に押す力になる。

### 2.2 ヤコビアン

関節 $`i`$ から手先までの水平ベクトルを $`\boldsymbol{r}_i`$ とすると

```math
\boldsymbol{r}_1 = R(\alpha_1)\boldsymbol{o}_2 + R(\alpha_2)\boldsymbol{o}_3 + R(\alpha_3)\boldsymbol{o}_4,\quad
\boldsymbol{r}_2 = R(\alpha_2)\boldsymbol{o}_3 + R(\alpha_3)\boldsymbol{o}_4,\quad
\boldsymbol{r}_3 = R(\alpha_3)\boldsymbol{o}_4
```

関節 $`i`$ が $`\dot q_i`$ で回ると手先は $`s_i \dot q_i`$ の角速度で $`\boldsymbol{r}_i`$ のまわりを回るので、

```math
J = \frac{\partial (x, y, \phi)}{\partial (q_1, q_2, q_3)}
= \begin{pmatrix}
-s_1 r_{1,y} & -s_2 r_{2,y} & -s_3 r_{3,y} \\
\ \ s_1 r_{1,x} & \ \ s_2 r_{2,x} & \ \ s_3 r_{3,x} \\
s_1 & s_2 & s_3
\end{pmatrix}
```

IK を式で解くので制御には使っていないが、特異点の確認に使える。

---

## 3. 逆運動学 (IK)

目標 $`(x, y, \phi)`$ から $`(q_1, q_2, q_3)`$ を求める。

### 3.1 手首の位置

手先の向き $`\phi`$ が分かっているので、最後のオフセット $`\boldsymbol{o}_4`$ を差し引けば J3 の位置 (手首) が決まる。

```math
\boldsymbol{p}_3 = \begin{pmatrix} x \\ y \end{pmatrix} - \boldsymbol{o}_1 - R(\phi)\,\boldsymbol{o}_4
```

### 3.2 2 リンクの IK

$`\boldsymbol{p}_3 = R(\alpha_1)\boldsymbol{o}_2 + R(\alpha_2)\boldsymbol{o}_3`$ を解く。
一般には $`\boldsymbol{o}_2, \boldsymbol{o}_3`$ が y 成分を持ってもよいように、長さと角度に分ける。

```math
L_1 = |\boldsymbol{o}_2|,\ c_1 = \angle\boldsymbol{o}_2,\qquad
L_2 = |\boldsymbol{o}_3|,\ c_2 = \angle\boldsymbol{o}_3
```

$`A = \alpha_1 + c_1`$, $`B = \alpha_2 + c_2`$ とおくと $`\boldsymbol{p}_3 = L_1 (\cos A, \sin A)^\top + L_2 (\cos B, \sin B)^\top`$ という普通の 2 リンクになる。
肘角 $`\beta = B - A`$ は余弦定理から

```math
\cos\beta = \frac{|\boldsymbol{p}_3|^2 - L_1^2 - L_2^2}{2 L_1 L_2},
\qquad
\beta = \sigma \arccos(\cos\beta),\quad \sigma \in \lbrace +1, -1 \rbrace
```

$`|\cos\beta| > 1`$ なら届かない (解なし)。$`\sigma`$ は肘を曲げる向きで、起動時の姿勢の符号に固定する
(特異点をまたいで反対側の解に飛ばないようにするため)。根元の角度は

```math
A = \mathrm{atan2}(p_{3,y},\ p_{3,x}) - \mathrm{atan2}\!\left(L_2 \sin\beta,\ L_1 + L_2\cos\beta\right)
```

### 3.3 関節角に戻す

```math
\alpha_1 = A - c_1,\qquad \alpha_2 = A + \beta - c_2
```

```math
q_1 = \frac{\alpha_1 - \psi_1}{s_1},\qquad
q_2 = \frac{\alpha_2 - \alpha_1 - \psi_2}{s_2},\qquad
q_3 = \frac{\phi - \alpha_2 - \psi_3}{s_3}
```

角度は $`2\pi`$ の不定性があるので、各関節を現在の指令値 $`q_i^\text{ref}`$ に最も近い値に揃える。

```math
q_i \leftarrow q_i^\text{ref} + \mathrm{wrap}(q_i - q_i^\text{ref}),\qquad
\mathrm{wrap}(a) = \mathrm{atan2}(\sin a, \cos a)
```

### 3.4 特異点

ヤコビアンの行列式は肘角だけで決まる。

```math
\det J = L_1 L_2 \sin\beta
```

このロボットでは $`c_1 = c_2 = 0`$ なので $`\beta = \psi_2 + s_2 q_2 = q_2 + \pi/4`$ となり、
$`q_2 = -45^\circ`$ でアームが伸びきって特異になる。
IK は特異点でも式としては解けるが、その近くでは目標のわずかな変化で関節角が大きく変わる。
そこで $`|\beta| < \beta_\text{min}`$ (既定 $`5^\circ`$) となる解は受け付けない。

---

## 4. 1 周期の処理

制御周期 $`\Delta t`$ (既定 50 Hz → 20 ms) ごとに次を行う。

### 4.1 操作指令の積分

ゲームパッドからの速度指令 $`\boldsymbol{v} = (v_x, v_y, \omega_z)`$ と J4 の角速度 $`\omega_t`$ を上限で切ったうえで積分し、
操作の目標 $`\boldsymbol{x}_\text{ref}`$ を作る。

```math
\boldsymbol{x}_\text{ref}' = \boldsymbol{x}_\text{ref} + \boldsymbol{v}\,\Delta t,
\qquad
q_4' = \mathrm{clip}\!\left(q_4 + \omega_t \Delta t,\ q_4^\text{min} + m,\ q_4^\text{max} - m\right)
```

($`m`$ は可動範囲のマージン、既定 $`1^\circ`$)。指令が `twist_timeout` (0.3 s) 以上途絶えたら $`\boldsymbol{v} = 0`$。

学習済みポリシーの参照関節角 (`/scara/cmd_reference_joints`) が来ているときは、$`\text{FK}`$ で手先の目標 $`\boldsymbol{x}_\text{tgt}`$ にし、
$`\boldsymbol{v} = (\boldsymbol{x}_\text{tgt} - \boldsymbol{x}_\text{ref}) / \Delta t`$ を上限 (`reference_max_*`) で切ったものを速度指令の代わりに使う (J4 も同様)。
以降の処理は手動操作と同じ。0 でない手動の速度指令があれば、そちらを優先する。

### 4.2 アドミッタンス (5 章)

外力から、手先のずれ $`\boldsymbol{e} \in \mathbb{R}^2`$ の候補 $`\boldsymbol{e}'`$ を 1 周期分計算する。

### 4.3 IK と縮退

実際の手先指令は

```math
\boldsymbol{x}_\text{cmd} = \boldsymbol{x}_\text{ref}' + \begin{pmatrix} \boldsymbol{e}' \\ 0 \end{pmatrix}
```

(ずれは位置だけで、向き $`\phi`$ には足さない)。これを IK で解き、次の条件をすべて満たせば採用する。

- 解がある (届く)
- 全関節が可動範囲 $`-`$ マージン の内側
- $`|\beta| \ge \beta_\text{min}`$

満たさない場合は、次の順に条件をゆるめて試す。

| 順 | 試す指令 | 意味 |
|---|---|---|
| 1 | $`\boldsymbol{x}_\text{ref}' + \boldsymbol{e}'`$ | 通常 |
| 2 | $`\boldsymbol{x}_\text{ref}' + \boldsymbol{e}`$ | ずれを据え置き、ずれの速度を 0 にする (アンチワインドアップ) |
| 3 | $`\boldsymbol{x}_\text{ref} + \boldsymbol{e}'`$ | 操作指令を据え置き、ずれだけ進める |
| 4 | $`\boldsymbol{x}_\text{ref} + \boldsymbol{e}`$ | 操作指令も進めない (その周期は J4 以外止まる) |

3 がないと、可動範囲の端で外向きの指令が続いている間、力を抜いてもずれが戻らず、押されても逃げなくなる
(指令を出し続けるポリシーで起きやすい)。

2 と 4 で速度を捨てるのは、壁に押し付けた状態で仮想の速度が溜まり続け、離れた瞬間に飛び出すのを防ぐため。

### 4.4 関節速度の上限

前回の関節指令 $`\boldsymbol{q}`$ からの変化が上限 $`\dot q_\text{max}`$ (既定 30 deg/s、ドライバと同じ) を超える場合、

```math
\rho = \frac{\max_i |q_i' - q_i|}{\Delta t},\qquad
k = \frac{\dot q_\text{max}}{\rho}\quad (\rho > \dot q_\text{max} \text{ のとき})
```

として、関節ではなく **手先の移動量** を $`k`$ 倍に縮めてから解き直す。

```math
\boldsymbol{x}_\text{ref}' \leftarrow \boldsymbol{x}_\text{ref} + k(\boldsymbol{x}_\text{ref}' - \boldsymbol{x}_\text{ref}),\quad
\boldsymbol{e}' \leftarrow \boldsymbol{e} + k(\boldsymbol{e}' - \boldsymbol{e}),\quad
\dot{\boldsymbol{e}}' \leftarrow k\,\dot{\boldsymbol{e}}',\quad
q_4' \leftarrow q_4 + k(q_4' - q_4)
```

関節ごとに別々に制限すると手先が狙った方向からずれるが、手先の移動量ごと縮めれば方向は保たれる。
特異点の近くでは手先の小さな移動にも大きな関節速度が必要になるので、この制限で自然に遅くなる。

### 4.5 基本姿勢への復帰

復帰の指令 (`/scara/home_request`) が来ている間は、速度指令の代わりに 4.1 の $`(\boldsymbol{x}_\text{ref}, q_4)`$ を
基本姿勢 $`\boldsymbol{q}_\text{home}`$ へ **関節空間で** 近づける。
アドミッタンスのずれ $`\boldsymbol{e}`$ を除いた参照の関節角 $`\boldsymbol{q}_\text{ref} = (\text{IK}(\boldsymbol{x}_\text{ref}), q_4)`$ から

```math
\Delta\boldsymbol{q} = \boldsymbol{q}_\text{home} - \boldsymbol{q}_\text{ref},\qquad
\boldsymbol{q}_\text{ref}' = \boldsymbol{q}_\text{ref}
  + \min\!\left(1,\ \frac{\dot q_\text{home}\,\Delta t}{\max_i |\Delta q_i|}\right)\Delta\boldsymbol{q},\qquad
\boldsymbol{x}_\text{ref}' = \text{FK}(\boldsymbol{q}_\text{ref}')
```

($`\dot q_\text{home}`$ は既定 10 deg/s)。全関節を同じ比率で動かすので、全関節が同時に基本姿勢に着く。
関節の可動範囲は箱型なので、両端が範囲内なら途中も範囲内に収まる。
肘角も両端の間を単調に動くので、両端が同じ向きなら特異点を通らない
(起動姿勢と基本姿勢で肘の向きが逆のときは、復帰を受け付けない)。

その後は通常と同じく、アドミッタンス・IK・関節速度の上限を通る。復帰中も外力を受ければ逃げる。

---

## 5. アドミッタンス制御

### 5.1 考え方

サーボは位置制御なので、力を直接指令することはできない。
そこで「力を受けたら位置をずらす」位置ベースのアドミッタンス制御を使う。
手先に仮想的な質量 $`M`$・ダンパ $`D`$・ばね $`K`$ が付いていると考え、ずれ $`\boldsymbol{e}`$ を

```math
M\ddot{\boldsymbol{e}} + D\dot{\boldsymbol{e}} + K\boldsymbol{e} = \boldsymbol{F}_\text{ext}
```

で動かす。$`\boldsymbol{e}`$ は水平面内の 2 次元ベクトルで、x と y で同じパラメータを使う (等方)。

- 操作の目標 $`\boldsymbol{x}_\text{ref}`$ は外力と無関係に操作どおり動き続ける。ロボットは「操作に追従しつつ、押されたぶんだけ逃げる」
- $`K > 0`$: 力を抜くと $`\boldsymbol{e} \to 0`$ となり、操作の軌道に戻る
- $`K = 0`$: 押された位置にとどまる (ダンパだけ)

伝達関数で書くと、力からずれへの 2 次遅れ系になる。

```math
\frac{E(s)}{F(s)} = \frac{1}{M s^2 + D s + K}
```

### 5.2 パラメータの意味

```math
\omega_n = \sqrt{\frac{K}{M}},\qquad
\zeta = \frac{D}{2\sqrt{KM}},\qquad
\boldsymbol{e}_\infty = \frac{\boldsymbol{F}}{K}
```

| 量 | 意味 | 大きくすると |
|---|---|---|
| $`K`$ | 定常のずれ $`F/K`$ を決める | 硬くなり、ずれが小さくなる |
| $`D`$ | 動きの粘り | ゆっくり逃げる、ゆっくり戻る |
| $`M`$ | 力の変化への反応の鈍さ | 押し始めの動き出しが遅れる |
| $`\zeta`$ | 減衰比 | $`\zeta < 1`$ で振動、$`\zeta = 1`$ で行き過ぎなしの最速、$`\zeta > 1`$ で鈍い |

既定値 $`M = 1`$ kg, $`D = 28`$ N·s/m, $`K = 200`$ N/m では
$`\omega_n \approx 14.1`$ rad/s, $`\zeta \approx 0.99`$ (ほぼ臨界減衰)。5 N で $`5/200 = 25`$ mm ずれる (5.3 の不感帯を引くと 23.5 mm)。

### 5.3 外力の前処理

1. **座標変換**: センサの力は tool0 座標で届くので、ベース座標に直して水平成分だけ使う。

   $`\displaystyle \boldsymbol{F}_\text{base} = R_\text{tool}\,\boldsymbol{F}_\text{tool},\qquad \boldsymbol{F} = (F_{\text{base},x},\ F_{\text{base},y})^\top`$

2. **上限**: $`|\boldsymbol{F}_\text{tool}| > F_\text{max}`$ (既定 30 N) なら $`F_\text{max}`$ に縮める (異常値対策)。

3. **不感帯**: 小さな力 (ノイズ) で動かないよう、大きさから $`\delta`$ (既定 0.3 N) を引く。向きは変えない。

   $`\displaystyle \boldsymbol{F} \leftarrow \frac{\max(0,\ |\boldsymbol{F}| - \delta)}{|\boldsymbol{F}|}\,\boldsymbol{F}`$

   このため定常のずれは $`(|\boldsymbol{F}| - \delta)/K`$ になる。

4. **途絶**: 力が `force_timeout` (0.3 s) 以上届かなければ $`\boldsymbol{F} = 0`$。

### 5.4 力に逆らう操作指令を捨てる

外力を受けている間 ($`\boldsymbol{F} \neq 0`$) は、4.1 で積分する速度指令から、力に逆らう向きの成分を取り除く。
力の向きを $`\boldsymbol{u} = \boldsymbol{F}/|\boldsymbol{F}|`$ として

```math
\boldsymbol{v}_{xy} \leftarrow
\begin{cases}
\boldsymbol{v}_{xy} - (\boldsymbol{v}_{xy}\cdot\boldsymbol{u})\,\boldsymbol{u} & (\boldsymbol{v}_{xy}\cdot\boldsymbol{u} < 0 \ \text{かつ}\ |\boldsymbol{F}_\text{meas}| > F_\text{yield})\\
\boldsymbol{v}_{xy} & (\text{それ以外})
\end{cases}
```

力と直交する成分と、力と同じ向きの成分はそのまま積分する (押されながら横に動かす、は効く)。

**理由**: これをしないと、押されている間も $`\boldsymbol{x}_\text{ref}`$ が力に逆らって前進し続ける。
指令 $`\boldsymbol{x}_\text{ref} + \boldsymbol{e}`$ は $`\boldsymbol{e}`$ が前進を打ち消すのでほぼ止まって見えるが、
力を抜くと $`\boldsymbol{e} \to 0`$ で溜まった前進分へ一気に戻る。
手で押さえている (環境が硬い) 場合はさらに悪く、$`\boldsymbol{e}`$ が上限 $`e_\text{max}`$ に張り付いた後は指令が押さえている手に向かって進む。
この処理で、押している間は「操作より力が勝つ」、力を抜くと押される前の軌道へ $`K`$ のばねで戻る、という動きになる。
手で押さえた相手に対しては、$`F_\text{yield}`$ 程度の力で止まる (押し付け力の上限になる)。

$`|\boldsymbol{F}_\text{meas}|`$ は不感帯を引く前の力の大きさ、$`F_\text{yield}`$ は `yield_force_threshold` (既定 1.0 N)。
しきい値を不感帯 $`\delta`$ とは別に設けるのは、FSR のゼロ点ずれ対策。
打撃のあと FSR の読みが何も触れていないのに $`\delta`$ をわずかに超えたままになることがあり、
しきい値がないと、その間ずっと力に逆らう向き (前向き) の操作が捨てられて効かなくなる。
$`F_\text{yield}`$ 以下の力でも、アドミッタンス自体は効く ($`\boldsymbol{e}`$ は $`F/K`$ だけずれる)。

`yield_command_to_force: false` で無効にできる (操作と外力を単純に足し合わせる)。

### 5.5 離散化 (半陰的オイラー法)

$`\boldsymbol{v} = \dot{\boldsymbol{e}}`$ として、速度を先に更新し、**新しい速度** で位置を更新する。

```math
\begin{aligned}
\boldsymbol{a}_k &= \frac{\boldsymbol{F}_k - D\,\boldsymbol{v}_k - K\,\boldsymbol{e}_k}{M} \\
\boldsymbol{v}_{k+1} &= \boldsymbol{v}_k + \boldsymbol{a}_k\,\Delta t \\
\boldsymbol{e}_{k+1} &= \boldsymbol{e}_k + \boldsymbol{v}_{k+1}\,\Delta t
\end{aligned}
```

普通の (陽的) オイラー法 $`\boldsymbol{e}_{k+1} = \boldsymbol{e}_k + \boldsymbol{v}_k\Delta t`$ は、減衰がないとき振幅が毎周期増えて発散する。
半陰的オイラー法は減衰がなくても振幅が保たれ、$`\omega_n \Delta t < 2`$ なら安定する。
既定値では $`\omega_n \Delta t \approx 14.1 \times 0.02 = 0.28`$ なので余裕がある。
$`K`$ を大きく・$`M`$ を小さくして $`\omega_n`$ を上げると、$`\Delta t`$ に対して粗くなり不安定に近づく。

### 5.6 飽和

ずれの速度と大きさに上限を設ける (既定 $`v_\text{max} = 0.1`$ m/s, $`e_\text{max} = 40`$ mm)。

```math
|\boldsymbol{v}_{k+1}| > v_\text{max} \Rightarrow \boldsymbol{v}_{k+1} \leftarrow \frac{v_\text{max}}{|\boldsymbol{v}_{k+1}|}\boldsymbol{v}_{k+1}
```

```math
|\boldsymbol{e}_{k+1}| > e_\text{max} \Rightarrow \boldsymbol{e}_{k+1} \leftarrow \frac{e_\text{max}}{|\boldsymbol{e}_{k+1}|}\boldsymbol{e}_{k+1}
```

上限に張り付いている間は、速度のうち外向きの成分を捨てる。

```math
\boldsymbol{v}_{k+1} \leftarrow \boldsymbol{v}_{k+1} - \frac{\max(0,\ \boldsymbol{v}_{k+1}\cdot\boldsymbol{e}_{k+1})}{e_\text{max}^2}\,\boldsymbol{e}_{k+1}
```

外向きの速度を残すと、力を抜いたときにまずその速度を打ち消す必要があり、戻り始めが遅れる。

### 5.7 状態の確定

5.5〜5.6 で求めた $`(\boldsymbol{e}_{k+1}, \boldsymbol{v}_{k+1})`$ は候補で、4.3 の IK で採用されたときだけ内部状態を更新する。
採用されなかったときは $`\boldsymbol{e}`$ を据え置き、$`\boldsymbol{v} = 0`$ にする。

---

## 6. FSR の値から力へ

[fsr_sensor_node.py](../my_scara_force_control_calculator/fsr_sensor_node.py) で、Arduino の AD 値 $`u`$ (0〜1023) を力の大きさ $`f`$ [N] にする。

1. **ゼロ点**: 起動直後の $`N`$ サンプル (既定 50) の中央値を $`u_0`$ とする
2. **校正表**: 実測した点 $`(u^{(j)}, f^{(j)})`$ の間を直線補間する

   $`\displaystyle \hat f = \mathrm{interp}\!\left(\max(0,\ u - u_0);\ \lbrace u^{(j)} \rbrace,\ \lbrace f^{(j)} \rbrace\right)`$

3. **ローパス** (1 次、カットオフ $`f_c`$、既定 10 Hz):

   $`\displaystyle f_k = f_{k-1} + \gamma\,(\hat f_k - f_{k-1}),\qquad \gamma = 1 - e^{-2\pi f_c \Delta t_k}`$

   $`\Delta t_k`$ は実際のサンプル間隔なので、送信間隔がばらついても同じ時定数になる。

4. **不感帯**: $`f_k \le \delta_f`$ (既定 0.3 N) なら 0

5. **向き**: FSR は押す力の大きさしか測れないので、センサ面の向き $`\boldsymbol{d}`$ (tool0 座標、既定 $`(0, -1, 0)`$) を固定で与える。

   $`\displaystyle \boldsymbol{F}_\text{tool} = f_k\,\frac{\boldsymbol{d}}{|\boldsymbol{d}|}`$

---

## 7. 全体のまとめ

```mermaid
flowchart TB
    subgraph op["操作 (4 章)"]
        direction LR
        pad["ゲームパッド<br/>速度指令 v"] -->|"積分"| xref["操作の目標<br/>x_ref"]
        xref --> sum(("+"))
        sum --> xcmd["手先指令<br/>x_cmd"]
        xcmd -->|"IK"| q["関節角 q"]
        q -->|"速度の上限"| drv["ドライバ"]
    end
    subgraph adm["外力 (5・6 章)"]
        direction LR
        fsr["FSR<br/>AD 値 u"] -->|"校正・LPF"| f["力の大きさ f"]
        f -->|"× d, R_tool"| F["外力 F"]
        F -->|"M ë + D ė + K e = F"| e["ずれ e"]
    end
    e --> sum
```

<details>
<summary>横長版 (スライド用。青: 操作 4 章 / 橙: 外力 5・6 章 / 緑: 指令から関節へ)</summary>

```mermaid
flowchart LR
    pad["ゲームパッド<br/>速度指令 v"] -->|"積分"| xref["操作の目標<br/>x_ref"]
    xref --> sum(("+"))
    sum --> xcmd["手先指令<br/>x_cmd"]
    xcmd -->|"IK"| q["関節角 q"]
    q -->|"速度の上限"| drv["ドライバ"]
    fsr["FSR<br/>AD 値 u"] -->|"校正・LPF"| f["力の大きさ f"]
    f -->|"× d, R_tool"| F["外力 F"]
    F -->|"M ë + D ė + K e = F"| e["ずれ e"]
    e --> sum
    classDef op fill:#e8f0fe,stroke:#4a6fb5,color:#1a1a1a
    classDef adm fill:#fdeee4,stroke:#c0703a,color:#1a1a1a
    classDef out fill:#eef6ea,stroke:#5a8f4a,color:#1a1a1a
    class pad,xref op
    class fsr,f,F,e adm
    class sum,xcmd,q,drv out
```

</details>
