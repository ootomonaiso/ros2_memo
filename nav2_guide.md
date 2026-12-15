# Nav2 の仕組みと調整トラブルシュート — 差動二輪掃除ロボ向け

> 対象: 半径0.18m・2D LiDAR の差動二輪掃除ロボ。3×2m のコースに幅0.8m の小道が2か所。ROS 2 Humble + Nav2。
> パラメータの数値は機体の実測に合わせて調整する前提（既定値は TurtleBot3 想定なのであくまで出発点）。

---

## 01 全体の流れ — データは一方通行

Nav2 の情報は左から右へ一本道で流れる。

```
センサ(/scan・/odom・TF)
  → 自己位置(AMCL、map→odom を補正)
    → コストマップ(壁＋障害物＋インフレーション)
      → プランナー(global、経路を1本引く)
        → コントローラ(local、cmd_vel を出す)
          → 車輪
```

押さえる点は2つ。

- コストマップは地図そのものではなく、地図とセンサから毎回作り直す「走れる/走れない」の判定表。
- 「経路を引く人(プランナー)」と「実際にハンドルを握る人(コントローラ)」は別物。混同すると設定がどこにも効かない。

どこか一段がズレると右側すべてが狂うので、不具合は必ずこの順で切り分ける。

---

## 02 座標フレーム (TF) — ここが狂うと全部狂う土台

Nav2 の全要素は TF の連鎖 `map → odom → base_link → laser` で座標を解決する。右へ行くほど実物に近く更新が速い、左へ行くほど地図に近くたまに飛ぶ。各矢印を誰が出すかが肝。

| 変換 | 出す主体 | 性質 |
|---|---|---|
| map→odom | AMCL / SLAM | ドリフト補正・たまに飛ぶ |
| odom→base_link | 車輪オドメトリ | 滑らか・でも徐々にズレる |
| base_link→laser | URDF 固定 | 取り付け位置・不変 |

**なぜ2段に分けるのか**: `odom→base_link` は飛ばないが徐々にズレる → 滑らかさ命の local が使う。`map→odom` は LiDAR で地図と照合して溜まったズレを一気に補正する → たまに飛ぶが正確なので global が使う。地図上の自己位置＝ `map→odom→base_link` の合成。

**つぶつぶが地図と合わない時の切り分け**:

- 止まっていてもズレる → `base_link→laser` の静的TF(特に yaw＝取り付け角度)か AMCL の自己位置。
- 回すとズレていく／旋回後に後ろが合わない → `odom→base_link` の回転が実機と不一致。差動二輪なら `wheel_separation`(車輪間距離)の実測ズレが本命。旋回のたびヘディングが育つ。

---

## 03 コストマップとレイヤー概念 — 走れなさを重ねて作る

コストマップは地面を5cm角のマスに切り、各マスに 0–254 の「走れなさ(コスト)」を入れた表。1枚で作るのでなく、性質の違う層(レイヤー)を下から重ねて合成し、各マスの最終コストは重なった層の最大値。

1. **static_layer** — 保存地図の壁。動かない既知の構造物。標準では global のみ。
2. **obstacle_layer / voxel_layer** — いま LiDAR が見ている障害物をリアルタイムに書込/消去。
3. **inflation_layer** — 上2層が置いた障害物の周りにコストの坂を盛る。必ず最後に重ねる。
4. **= master costmap** — 各マス＝上の層の最大コスト。プランナー/コントローラが実際に参照するのはこの合成結果。

`plugins` に並べた順がそのまま積む順。LiDAR だけの機体なら voxel(3D)は不要で、2D の `obstacle_layer` で十分軽い。local にも地図の壁を入れたいなら、local の `plugins` に `static_layer` を足す(標準では入っていないことが多い)。

---

## 04 インフレーションと「青」の正体

ロボットは点ではなく半径0.18mの円だが、プランナーは計算を軽くするためロボットを点として扱い、代わりに障害物の方を太らせる。これがインフレーション。壁の周りにコストの坂を作り、点が坂を避ければ結果的に円が壁を避けたことになる。RViz で「青」に見えるのがこの坂。

効くツマミは2つ。

- `inflation_radius` … 坂をどこまで広げるか [m]。壁からこの距離までコストが乗る。
- `cost_scaling_factor` … 坂の急さ。大きい＝壁際で急に下がる＝壁ギリを通れる。小さい＝なだらか＝中央に寄る。

**0.8m の小道で詰まる理由**: `inflation_radius` が通路の半幅に対して大きすぎると、通路のどこにいても坂の上＝青になり、コスト0の芯が1マスも残らない。すると「青を避けて進む」こと自体が不可能になる。目安は次式を下回ること。

```
inflation_radius < 通路幅 ÷ 2 − ロボ半径 = 0.80 ÷ 2 − 0.18 = 0.22
```

曲がり角では、進行方向の突き当たり壁の青が手前まで伸び、さらに2方向の壁の青が重なって inscribed(≒衝突扱い)まで跳ね上がる。だから曲がり始めの地点で前方を青に塞がれ動けなくなる。

---

## 05 global と local の違い — 一番つまずく所

Nav2 にはコストマップも経路計画の仕組みも2セットある。カーナビに例えると一発。

- **global** ＝ 出発前にルート全体を引くナビ画面。地図全体を俯瞰し、ゴールまでの線を1本引く。
- **local** ＝ いまハンドルを握るドライバー。足元数メートルだけ見て、飛び出しを避けつつナビの線に沿ってアクセルとハンドルを操作する。

| 観点 | global_costmap + planner_server | local_costmap + controller_server |
|---|---|---|
| 役割 | 全体を俯瞰してルートを引く | 足元を見て実際に動かす |
| 基準フレーム | map(地図全体が必要) | odom(滑らか優先・飛ぶと危険) |
| 範囲 | コース全体 3×2m を丸ごと | ロボ中心の窓(例3×3m)が一緒に動く |
| 使う層 | static＋obstacle＋inflation | obstacle＋inflation(標準はstaticなし) |
| 更新頻度 | 低い(1Hz程度) | 高い(20Hz) |
| 成果物 | スタート→ゴールの経路(線)1本 | 毎周期の速度指令 cmd_vel |
| 中の人 | NavFn / Smac | DWB / MPPI |

**なぜ global は map 基準・local は odom 基準か**: global は地図のどこを通るかの話なので map 基準でないと成立しない。local は20Hzでハンドルを切るので、AMCL の補正で座標がピョンと飛ぶとガクガクして危ない。だから飛ばない odom 基準で動く。これが TF を2段に分けた理由そのもの(02章)。

**症状の読み解き**: 線がギリを攻めるのは global の仕事(最短を引くので角の内側を舐める)。本体が青に突っ込んで止まるのは local の仕事(その線に忠実に従い、青に入っても減点が小さいと止まらない)。どちらの costmap も元をたどれば02章のTFと04章のinflationに支配される。だから足回りの計測を直すのが先。

---

## 06 プランナー vs コントローラ — 引く人と握る人

経路を引くプランナー(global)と、その線に沿って実際に cmd_vel を出すコントローラ(local)は別人。治す場所が違う。

**プランナー(引く人・global)**: 既定の NavfnPlanner はダイクストラ/A* で最短に近い線を引くため、角の内側を舐めがち。外へ膨らませたいなら inflation の坂を強めるか、コスト考慮型の Smac Planner に替える。線の形はここで決まる。

**コントローラ(握る人・local)**: 既定の DWB は速度候補を多数未来へシミュレーションし、評価関数(critics)で採点して最も良い速度を選ぶ。各 critic の重みが性格を決める。

- `PathDist / PathAlign` … 経路への吸着。大きいほど線にピッタリ。
- `GoalDist / GoalAlign` … ゴールへの引力。
- `BaseObstacle` … 障害物(青)への拒否感。小さすぎると青に平気で突っ込む。
- `sim_time` … 何秒先まで読むか。長い＝大回り/内切りで狭所が苦手、短い＝小回り。

**DWB が狭所の曲がり角で苦手なこと**: DWB は前進しながら弧で曲がるのが前提で、その場に近い回頭(90°・180°の向き変え)が苦手。角で前進候補が全部壁に刺さると速度0のまま固まる。これは重み調整では直りにくい構造の問題。`RotationShimController`(進む前に回頭)を前段に、または `MPPIController`(狭所・バックに強い)に替えると解消することが多い。

---

## 07 自己位置推定 (AMCL) と足回り

AMCL はパーティクルフィルタ。「たぶんここ」という候補(粒)を多数ばらまき、LiDAR の見え方が地図と最も合う候補を生き残らせることで自己位置を推定し、結果を `map→odom` の TF として出す。LiDAR 点が地図と合うかはこの生死判定そのもので、合わなければ03章のコストマップが丸ごと間違った場所に描かれる。

- `robot_model_type` … 差動二輪は必ず `DifferentialMotionModel`。
- `alpha1〜4` … オドメトリの誤差モデル。滑る機体・旋回でズレる機体は `alpha1`(回転→回転)を上げると粒の散らし方が実態に合い収束しやすい。
- 起動直後は未収束なので、2D Pose Estimate を置いたあとその場で軽く旋回させて粒を収束させるのが実務のコツ。

**AMCL は最後の補正に過ぎない**: 土台の `odom→base_link`(車輪オドメトリ)が狂っていると、AMCL は毎回大きなズレを補正し続ける羽目になり、補正のたび座標が飛んで挙動が荒れる。旋回でズレが育つなら、まず `wheel_separation` を実測で合わせる(手で正確に360°回して `/odom` が約6.28rad を返すか)。ここが Nav2 の全精度の地面。

---

## 08 どれが何に効くか・早見表

上ほど土台に近く、影響範囲が広い。

| 要素 | 属する段 | いじる/狂うと | 症状との関係 |
|---|---|---|---|
| `wheel_separation` | 02 TF odom→base | 回転測定が過大/過小、旋回でヘディングが育つ | 最有力の親玉。旋回でつぶつぶが剥がれる |
| `base_link→laser` 静的TF | 02 TF | 点が常に回転/平行移動してズレる | 止まっても合わないならこれ |
| AMCL `alpha1` ほか | 自己位置 | 上げると滑りに強く収束しやすい。上げすぎはブレる | 旋回で自己位置を見失う時の緩和 |
| `robot_radius` | 03 両costmap | 大きいほど通行幅が削れる。実測+わずかな余裕に | 実18cmより盛ると角の余地を自分で狭める |
| `inflation_radius` | 04 両costmap | 大きい＝青が広がる。通路半幅超で芯が消える | 曲がり始めで前を塞ぐ。通路幅に合わせ下げる |
| `cost_scaling_factor` | 04 両costmap | 大きい＝急な坂＝壁ギリ可。小さい＝中央寄り | 余裕のある角で線を外へ膨らませたい時 |
| プランナー種別 NavFn/Smac | 05 global | NavFnは最短＝角を舐める。Smacは曲率考慮 | ギリギリの線を根本から直す時 |
| `BaseObstacle.scale` | 06 local/DWB | 小さい＝青に入る。上げると距離をとる | 本体が青に突っ込む主犯の一つ。0.02は実質ゼロ |
| `sim_time` | 06 local/DWB | 長い＝大回り/内切り。短い＝小回り | 角で前候補が壁に刺さり固まるのを緩和 |
| コントローラ種別 DWB/Shim/MPPI | 06 local | DWBは回頭が苦手。Shim/MPPIは狭所・向き変えに強い | 曲がり始めで積むの構造的解 |
| `xy/yaw_goal_tolerance` | goal checker | 大きいほどゴール判定が甘い | 折り返しレーンがズレる/ゴール付近でぐるぐる |

---

## 09 「通るな」をなぞる正体 — 青は壁じゃなく通行料

コスト的に「通るな」な色なのに経路がそこをなぞるのは、バグではなく Nav2 のコスト設計を知らないと必ず引っかかる仕様。ハードに禁止なのは **253 と 254 だけ**。

| コスト値 | 意味 | プランナーの扱い |
|---|---|---|
| 0 | 完全に自由 | タダで通れる |
| 1–252 | インフレーション(青の坂) | **通れる。ただし割高**(ソフトコスト) |
| 253 | inscribed(中心が入ると必ず衝突) | **禁止**(ハード) |
| 254 | lethal(障害物そのもの) | **禁止**(ハード) |
| 255 | unknown(未知) | `allow_unknown` 次第 |

重なる理由は4つ。

1. **青は壁でなく通行料だから(9割の答え)**。プランナーは「青を絶対通らない」のでなく「青を通る割高さ」と「遠回りの長さ」を天秤にかける。角の内側の青を突っ切る方が合計コストが安ければ、迷わず青をショートカットする。
2. **NavFn は青の割高さを弱くしか効かせられず、しかも yaml で調整不可**。内部は `cost = 50(中立) + 係数 × コスト` で中立コストが支配的 → 角を舐める。この係数は Nav2 の yaml に露出していない定数なので、NavFn のまま打てる手は inflation 側だけ。
3. **2枚の costmap を取り違えている**。RViz で見ている「通るな」が local で、経路を引いたのは global というズレ。global 側で障害物が未反映/インフレが薄いと global 的には合法な線を引く。
4. **robot_radius が小さく禁止の輪(253)が細い**。実測より小さく設定すると禁止の輪が細くなり、プランナーがその隙間に針の穴を通す。

**一行で**: プランナーは「青を避けろ」と命令されていない。「なるべく安く行け」と言われているだけ。避けさせたければ (a) 通行料を上げる(inflation/cost_scaling)、(b) 通行料をちゃんと効かせる Smac にする、(c) ハード禁止(253)の輪を正しい太さにする(robot_radius) のどれか。

---

## 10 調整トラブルシュート手順 — バカ詳しい版

上から順に。各フェーズは「前のフェーズが正しい」前提で成り立つので飛ばさない。鉄則は **「1回に1パラメータだけ変えて RViz で確認」**。まとめて変えると何が効いたか分からなくなる。

### PHASE 0 — 土台を疑う（ここが腐ってたら以降全部無駄）

1. TF が繋がっているか。`ros2 run tf2_tools view_frames` で map→odom→base_link→laser が一本で繋がり、切れ目や二重がないか。
2. LiDAR 点が地図と重なるか。静止時にピタッと合うか。ズレるならコストマップが丸ごと嘘。planner 調整に進む前にここを直す(オドメトリ校正・地図掃除)。
3. `use_sim_time` が全ノードで揃っているか。実機 False / Gazebo True。1ノードだけ違うと TF がカクつき青の位置がズレて見える。
4. `robot_radius` が実測か(local/global 両方)。実0.18+わずかな余裕。盛りすぎ＝通れない、小さすぎ＝針の穴を通す。

### PHASE 1 — 切り分け（どっちの costmap・どっちの段か）

RViz で global_costmap と local_costmap を別々に表示し、さらに global の Path(緑線)を出す。角を通らせて観察:

- 緑の線そのものが青/253 を貫く → プランナーの問題。**PHASE 2** へ。
- 緑の線は綺麗。でも実機が線を外れて青へ → コントローラの問題。**PHASE 3** へ。
- 「通るな」の青が片方の costmap にしかない → 取り違え(09章・理由3)。両 costmap の plugins/inflation を揃える。

### PHASE 2 — プランナーが青をなぞる（global）

1. global_costmap の inflation を実際に見る。local でなく global 側に青の坂が乗っているか。plugins の順は static→obstacle→inflation。
2. 通行料を上げる: `cost_scaling_factor` を下げる。小さい＝なだらかに広がり中央の方が明確に安くなる → 線が中央へ寄る。まず 3.0→2.0 など。
3. それでも角を舐めるなら NavFn を諦める。NavFn は青の割高さを yaml で強められない(09章・理由2)。差動二輪なら **SmacPlanner2D** に替える。非致死コストをちゃんと嫌うので通路中央を通り角を丸める。
4. Smac の中央寄せ強度 `cost_travel_multiplier` を上げる。既定2.0。大きいほど高コスト域を嫌って中央へ。上げすぎると通路全幅が台地になり逆に中央を選べないので 2〜4 で詰める。
5. 禁止系の保険。`allow_unknown: false`、`tolerance` を小さく。Smac は radius モードで(footprint モードは重く、過去に素通りバグあり)。

```yaml
# SmacPlanner2D 最小例（差動二輪・円形）
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_smac_planner/SmacPlanner2D"
      tolerance: 0.125
      allow_unknown: false
      max_iterations: 1000000
      max_planning_time: 2.0
      cost_travel_multiplier: 3.0   # ↑で中央寄せ強化
      use_final_approach_orientation: false
```

### PHASE 3 — 線は良いのに実機が青へ突っ込む（local / コントローラ）

1. DWB の障害物拒否感を上げる: `BaseObstacle.scale`。既定 0.02 は実質ゼロ＝青に平気で入る主犯。0.02→0.1→0.3 と上げて少しずつ。
2. 先読みを短く: `sim_time` を下げる。1.7→1.0。長いと大回り/内切りして狭所の角で青に刺さる。
3. 経路吸着と障害物回避の綱引きを調整。`PathDist/PathAlign` が強すぎると線が少し青寄りでも忠実に突っ込む。`BaseObstacle` とのバランスで詰める。
4. 曲がり角で固まる・回れないなら構造を替える。`RotationShimController`(進む前に回頭)を前段に、または `MPPIController`(狭所・バックに強く障害物コストを明示的に嫌う)へ。重み調整では直らない。
5. コントローラ側の衝突判定も footprint か radius か確認。local_costmap の robot_radius/footprint が実機とズレていると local で誤判定して突っ込む。

### PHASE 4 — 検証ループ（毎回これ）

1. 1パラメータだけ変える。
2. RViz で global Path・local costmap・実機の軌跡を同時に見て、同じ角で再現。
3. 良化/悪化/無変化をメモ(値と結果を1行ずつ)。効かなかった変更は戻す。効いた変更だけ残す。

**今回の症状への最短ルート**: 「緑の線そのものがギリを攻める」= PHASE 2。NavFn のままでは限界なので ① `cost_scaling_factor` を下げて中央寄せ → ② 改善しなければ SmacPlanner2D + `cost_travel_multiplier` が本線。並行して「本体が青に突っ込んで止まる」= PHASE 3 の `BaseObstacle.scale`↑ と `sim_time`↓、曲がり始めで固まるなら RotationShim / MPPI。ただし PHASE 0(つぶつぶが地図と合う)が先、は不変。

---

## 参考

- [Smac Planner — Nav2 Docs](https://docs.nav2.org/configuration/packages/smac/configuring-smac-hybrid.html)
- [navigation2 Issue #2207 — Smac planning through high cost areas](https://github.com/ros-planning/navigation2/issues/2207)
- [navigation2 Issue #2520 — smac_planner tuning](https://github.com/ros-navigation/navigation2/issues/2520)
- [ROS Navigation Tuning Guide (Zheng, 2016) arXiv:1706.09068](https://arxiv.org/pdf/1706.09068)
- [nav2_navfn_planner navfn.cpp](https://github.com/ros-planning/navigation2/blob/main/nav2_navfn_planner/src/navfn.cpp)
