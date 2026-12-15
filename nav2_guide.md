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

---

# 付録A 設定の前提知識 — これを押さえてから触る

パラメータをいじる前に、ここで出てくる言葉と単位の意味を分かっていないと「どの値を何に合わせるか」が判断できない。先にこれ。

## A-1 フレームと TF

Nav2 は全部「どのフレーム基準の座標か」で動く(02章)。設定に出てくる4つのフレーム:

| フレーム | 意味 | 典型名 |
|---|---|---|
| `map` | 地図の原点。動かない世界基準 | `map` |
| `odom` | 走り始めた地点基準。連続だが徐々にズレる | `odom` |
| `base_link` | ロボット本体の中心 | `base_link` |
| `base_footprint` | 本体を地面に投影した点(高さ0) | `base_footprint` |

- 設定ファイルの `global_frame` / `robot_base_frame` / `odom_frame_id` などは、**自分の TF に実在する名前**に揃える。実在しない名前を書くと無言で動かない。
- 確認コマンド: `ros2 run tf2_tools view_frames`(PDF が出る) / `ros2 run tf2_ros tf2_echo map base_link`。
- TB3 の既定は `base_link` と `base_footprint` が混在している。自機にどちらがあるかで統一する。

## A-2 トピック名

実機のノードが出している名前に合わせる。ズレていると costmap に何も入らない/自己位置が更新されない。

| 設定項目 | 既定 | 中身 |
|---|---|---|
| `scan_topic` / `topic`(obstacle源) | `/scan` | LiDAR の `sensor_msgs/LaserScan` |
| `odom_topic` | `/odom` | `nav_msgs/Odometry`(車輪オドメトリ) |
| (出力) | `/cmd_vel` | コントローラが出す `geometry_msgs/Twist` |

確認: `ros2 topic list` / `ros2 topic echo /scan --once`。

## A-3 単位系（混同事故が一番多い）

| 量 | 単位 | 備考 |
|---|---|---|
| 距離・半径・幅 | m(メートル) | cm ではない。18cm は `0.18` |
| 角度・向き | rad(ラジアン) | `0.25rad ≒ 14°`、`1rad ≒ 57°`、`π ≒ 3.14`、`2π ≒ 6.28` |
| 並進速度 | m/s | |
| 角速度 | rad/s | |
| 並進加速度 | m/s² | 減速は負で書く(`-2.5`) |
| 周期・頻度 | Hz(1秒あたり回数) | `20.0` = 毎秒20回 |
| 時間 | s(秒) | ただし BT 系は ms(ミリ秒)。桁を間違えやすい |

## A-4 robot_radius と footprint / inscribed・circumscribed

ロボットの形の与え方は2通り。**local と global で必ず同じ**にする。

- **円形**: `robot_radius: 0.20` だけ書く。差動二輪の掃除ロボは普通これ。
- **多角形**: `robot_radius` を消して `footprint: "[[x1,y1],[x2,y2],...]"` を base_link 原点からの頂点で書く。四角い機体向け。

関連する内部概念(09章の253と直結):

- **inscribed radius(内接半径)**: footprint に内側から接する円の半径。ここに障害物が入ると**必ず衝突** → コスト253。円形なら `robot_radius` そのもの。
- **circumscribed radius(外接半径)**: footprint を外から囲む円。ここより内は「向き次第で当たるかも」。
- `inflation_radius` はこの inscribed/circumscribed より**外側**まで坂を伸ばして余裕を作る役。だから `inflation_radius > robot_radius` が基本。

## A-5 costmap の二段ネスト構造（書き間違い多発ポイント）

costmap だけ YAML が2段深い。名前空間 `local_costmap` の中にノード `local_costmap` があるため。

```yaml
local_costmap:
  local_costmap:        # ← この2段目を忘れると読み込まれない
    ros__parameters:
      ...
```

`global_costmap` も同じ。他のノード(amcl, controller_server 等)は1段。

## A-6 プラグイン名の対応（名前は自分で決める）

`〇〇_plugins:` に書いた**任意の名前**と、同名のブロックが対応する。名前が食い違うと読み込めない。

```yaml
controller_plugins: ["FollowPath"]   # この名前が
FollowPath:                          # ここと一致している必要がある
  plugin: "dwb_core::DWBLocalPlanner"  # 実体のクラスはこれ
```

同様に `planner_plugins`↔`GridBased`、`goal_checker_plugins`↔`general_goal_checker`、`controller_plugins` の `progress_checker_plugin` など。

## A-7 速度・加速度は3か所で揃える

同じ上限を複数ノードが持っている。**片方だけ変えると小さい方で頭打ち**になる罠。

| 量 | DWB(`FollowPath`) | velocity_smoother | behavior_server |
|---|---|---|---|
| 前進最高速 | `max_vel_x` / `max_speed_xy` | `max_velocity[0]` | — |
| 最大角速度 | `max_vel_theta` | `max_velocity[2]` | `max_rotational_vel` |
| 並進加速度 | `acc_lim_x` / `decel_lim_x` | `max_accel[0]` / `max_decel[0]` | — |
| 角加速度 | `acc_lim_theta` | `max_accel[2]` | `rotational_acc_lim` |

velocity_smoother の配列は `[x, y, theta]` の順。

## A-8 実機で先に測っておく物理値

設定の「正解」はカタログでなく実測。最低これだけ測る:

- 本体半径(または footprint 頂点) → `robot_radius`
- 出せる最高前進速度・最大角速度 → `max_vel_x` / `max_vel_theta`
- 実際の加減速の限界 → `acc_lim_*` / `decel_lim_*`
- 車輪間距離・タイヤ半径 → オドメトリ側(`wheel_separation` / `wheel_radius`)。07章の校正の土台
- LiDAR の有効レンジ・取り付け位置と向き → `obstacle_max_range` / `base_link→laser` TF

## A-9 use_sim_time

**実機 = False、Gazebo等シミュレーション = True**。全ノードで揃える。1つだけ違うと時刻がズレて TF がカクつき、costmap がおかしく見える(10章 PHASE 0)。launch から一括で渡せる場合が多い。

---

# 付録B global_costmap と local_costmap のレイヤー役割

同じ名前のレイヤーでも、global と local では**使われ方が違う**。ここを混同すると「どっちに何を入れるか」で間違える。

| レイヤー | global_costmap での役割 | local_costmap での役割 |
|---|---|---|
| `static_layer` | **主役**。map_server の保存地図(壁)を読み込む。経路計画の土台 | 標準では**使わない**(local は odom 基準。地図を貼ると AMCL 補正でズレる)。入れるなら明示追加 |
| `obstacle_layer` | 地図に無い障害物を LiDAR で追記。地図更新の補助 | **主役**。リアルタイム回避の中心。人や動いた物をここで検知 |
| `voxel_layer` | 3Dセンサ(深度カメラ)向け。2D LiDAR だけなら obstacle_layer で代替可 | 同左。2D LiDAR だけなら obstacle_layer で十分軽い |
| `inflation_layer` | 壁からの**離れ具合**を決める。経路が壁をかすめるか中央を通るかに効く(09章) | 実走行時の**回避マージン**。DWB が青に突っ込むかに効く |

役割の違いから来る実務ポイント:

- **static は基本 global だけ**。local に地図壁を足したい特別な理由(地図外から入る等)がなければ、local は obstacle + inflation の2枚で十分。
- **inflation は両方に要る**が、狙いが違う。global 側は「線を壁から離す」、local 側は「実機を壁から離す」。両方 robot_radius と整合させる。
- `plugins:` の並び順＝重ねる順。**inflation_layer は必ず最後**(他の層が置いた障害物の上に坂を盛るため)。
- `observation_sources`(例 `scan`)で書いた名前と、その下のブロック名(`scan:`)を一致させる。複数センサはスペース区切り("scan camera")。

obstacle/voxel レイヤーの主要サブ項目:

| 項目 | 単位 | 意味 |
|---|---|---|
| `marking` | — | 当たった点を障害物として書き込む |
| `clearing` | — | レイトレースで「空いている」所を消す |
| `obstacle_max_range` | m | この距離までの点を障害物登録 |
| `raytrace_max_range` | m | この距離まで空きとして消す。obstacle より少し大きくが定石 |
| `max_obstacle_height` | m | これより高い点は無視 |

---

# 付録C 主要パラメータ・リファレンス（ノード別）

実機調整で触る頻度の高い項目。単位と「どう動かすか」をセットで。既定値は TurtleBot3 想定の出発点。

## C-1 amcl（自己位置・07章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `robot_model_type` | — | 差動二輪は `nav2_amcl::DifferentialMotionModel` 固定 |
| `alpha1` | — | 回転→回転の誤差。旋回で滑る/ズレるなら上げる |
| `alpha2`〜`alpha4` | — | 並進⇄回転の誤差。オドメトリが雑なら上げる。上げすぎは推定がブレる |
| `min_particles`/`max_particles` | 個 | 粒の数。重いなら減らす、見失うなら増やす |
| `update_min_d` | m | この距離動いたら更新。小さいほどこまめ(負荷↑) |
| `update_min_a` | rad | この角度回ったら更新 |
| `laser_max_range` | m | 使うレーザー最大距離。`-1.0` でセンサ値 |
| `transform_tolerance` | s | TF の許容遅れ |

## C-2 controller_server（共通・06章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `controller_frequency` | Hz | 制御周期。ラズパイで重いなら 20→10 |
| `min_x_velocity_threshold` | m/s | これ未満の実速度は0とみなす |
| `failure_tolerance` | s | 失敗し続けても許す時間。`0`で即失敗、`-1`で無限 |
| `progress_checker.required_movement_radius` | m | この距離動けば「進捗あり」 |
| `progress_checker.movement_time_allowance` | s | この時間内に上を動けなければ失敗→リカバリ |
| `general_goal_checker.xy_goal_tolerance` | m | ゴール位置の許容誤差 |
| `general_goal_checker.yaw_goal_tolerance` | rad | ゴール向きの許容誤差(0.25≒14°) |
| `general_goal_checker.stateful` | — | True=一度位置が入れば以降は向きだけ判定 |

## C-3 FollowPath = DWB（ローカルプランナー・06章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `max_vel_x` / `min_vel_x` | m/s | 前進最高速 / 後退(負で後退可) |
| `max_vel_theta` | rad/s | 最大角速度 |
| `max_speed_xy` | m/s | 合成速度上限。普通 max_vel_x と同じ |
| `acc_lim_x` / `decel_lim_x` | m/s² | 並進加減速(減速は負) |
| `acc_lim_theta` / `decel_lim_theta` | rad/s² | 角加減速 |
| `vx_samples` / `vtheta_samples` | 個 | 速度候補数。増やすと滑らか・負荷↑ |
| `sim_time` | s | 何秒先までシミュレーション。長い=大回り/狭所苦手、短い=小回り |
| `BaseObstacle.scale` | — | 障害物(青)回避の重み。小さいと青に突っ込む |
| `PathDist.scale`/`PathAlign.scale` | — | 経路への吸着 |
| `GoalDist.scale`/`GoalAlign.scale` | — | ゴールへの引力 |
| `RotateToGoal.scale` | — | ゴール付近で向きを合わせる |
| `xy_goal_tolerance` | m | DWB内部の許容。goal_checker と揃える |

## C-4 costmap 共通（local / global・03/05章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `global_frame` | — | local=`odom` / global=`map` |
| `robot_base_frame` | — | 本体フレーム(例 `base_link`) |
| `update_frequency` | Hz | 更新頻度。local は高め(5)、global は低め(1)でOK |
| `resolution` | m | 1セルの大きさ。地図と合わせる(0.05が無難) |
| `robot_radius` | m | ロボ半径。**local/global 同値**。実測+余裕 |
| `rolling_window`(local) | — | True=ロボ中心で窓を動かす |
| `width`/`height`(local) | m | 窓の大きさ。速い機体は広げる |
| `track_unknown_space`(global) | — | 未知領域を「未知」として扱う |

## C-5 inflation_layer（04/09章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `inflation_radius` | m | 坂を伸ばす距離。通路幅に合わせる。`< 通路幅/2 − robot_radius` |
| `cost_scaling_factor` | — | 坂の急さ。大=壁ギリ可、小=中央寄り |

## C-6 planner_server（グローバルプランナー・06/10章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `plugin` | — | `NavfnPlanner`(最短・角を舐める) / `SmacPlanner2D`(コスト考慮・中央寄り) |
| `tolerance` | m | ゴールが障害物内のとき手前で妥協する距離 |
| `use_astar`(NavFn) | — | True=A*(速い) / False=ダイクストラ |
| `allow_unknown` | — | 未知領域を通る経路を許すか |
| `cost_travel_multiplier`(Smac2D) | — | 中央寄せ強度。2.0既定、上げると中央へ(2〜4) |

## C-7 behavior_server（リカバリ・06章）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `simulate_ahead_time` | s | 何秒先まで衝突チェック。狭所で誤判定するなら下げる |
| `max_rotational_vel` | rad/s | spin(その場回転)の速度 |
| `min_rotational_vel` | rad/s | 小さすぎると摩擦で回れない |
| `rotational_acc_lim` | rad/s² | 回転加速度 |

## C-8 velocity_smoother（出力整形・A-7）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `max_velocity` | [m/s,m/s,rad/s] | `[x,y,theta]`。DWB と揃える |
| `min_velocity` | 同上 | 後退・逆回転上限(負) |
| `max_accel`/`max_decel` | [m/s²,…] | DWB の acc/decel と揃える |
| `feedback` | — | `OPEN_LOOP`(指令基準) / `CLOSED_LOOP`(odom実速度基準) |
| `deadband_velocity` | [x,y,theta] | これ未満を0に。低速でモーターが鳴るなら少し入れる |

## C-9 bt_navigator / map_server（司令塔・地図）

| 項目 | 単位 | 意味 / 調整 |
|---|---|---|
| `bt_navigator.global_frame` | — | `map` |
| `bt_navigator.robot_base_frame` | — | `base_link` |
| `bt_navigator.odom_topic` | — | `/odom` |
| `bt_navigator.plugin_lib_names` | — | Humble では必須。消すと BT 読込で落ちる。触らない |
| `map_server.yaml_filename` | — | 地図 yaml のパス。通常 launch の `map:=` で上書き |

