# NavFn → SmacPlanner2D 置き換えガイド（差動二輪）

> 目的: グローバルプランナーを `NavfnPlanner` から `SmacPlanner2D` に差し替え、
> 「角を舐める／ギリギリの線」を直し、通路中央を通り角を丸める経路にする。
> 対象は半径0.18m の差動二輪。Smac3兄弟のうち**運動制約なしの `SmacPlanner2D`** を使う（`Hybrid` は車用なので使わない）。
> 背景は `nav2_guide.md` の 06・09・10章を参照。

---

## 0. 前提確認（30秒）

`SmacPlanner2D` は `nav2_smac_planner` パッケージ。標準の Nav2 バイナリ（`ros-humble-navigation2`）に同梱されているので普通は入っている。念のため:

```bash
ros2 pkg prefix nav2_smac_planner
# パスが返ればOK。何も出なければ:
sudo apt install ros-humble-nav2-smac-planner
```

変更するのは **`planner_server` ノードの中の `GridBased:` ブロックだけ**。他のノード（controller_server, costmap, amcl …）は触らない。

---

## 1. 置き換え手順

### Before（現状・NavFn）

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
```

### After（SmacPlanner2D）

`GridBased:` ブロックを丸ごと下で置き換える。`planner_plugins: ["GridBased"]` という**名前はそのままでOK**（任意名なので）。

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_smac_planner/SmacPlanner2D"
      tolerance: 0.125                 # ゴール許容距離 [m]。goal_checker と整合
      downsample_costmap: false        # costmap を粗くしてから計画（軽量化）。狭所では false
      downsampling_factor: 1
      allow_unknown: true              # 未知領域を通す。地図が不完全なら true
      max_iterations: 1000000          # 探索の上限反復（事実上無制限）
      max_on_approach_iterations: 1000 # ゴール近傍での詰めの反復
      max_planning_time: 2.0           # 1回の計画の制限時間 [s]
      cost_travel_multiplier: 2.0      # ★中央寄せ強度。大きいほど壁から離れる（2〜4で調整）
      use_final_approach_orientation: false
      smoother:                        # 経路を滑らかにする仕上げ
        max_iterations: 1000
        w_smooth: 0.3                  # 滑らかさの重み
        w_data: 0.2                    # 元経路への忠実さの重み
        tolerance: 1.0e-10
```

これだけ。保存して Nav2 を再起動（launch し直し）。

---

## 2. 各パラメータの意味と調整の勘どころ

| 項目 | 単位 | 役割 / 調整 |
|---|---|---|
| `tolerance` | m | ゴールが障害物内等で到達不能なとき、この距離手前で妥協。`general_goal_checker.xy_goal_tolerance` とだいたい揃える |
| `cost_travel_multiplier` | — | **これが NavFn に無かった“空気を読む”ツマミ。** 大きいほど高コスト域（青）を嫌い中央を通る。既定2.0。角を舐めるなら 3〜4 へ。上げすぎると通路全幅が「同じく嫌」の台地になり逆に中央を選べない |
| `allow_unknown` | — | 未知を通る経路を許すか。安全重視なら `false` |
| `downsample_costmap` | — | `true` で costmap を粗くして高速化。**80cm の狭所では `false`**（粗くすると通路が潰れる） |
| `max_planning_time` | s | 超えると計画失敗。小さいコースなら 2.0 で十分 |
| `smoother.w_smooth` / `w_data` | — | w_smooth↑で滑らか、w_data↑で元経路に忠実。角のカクつきが気になれば w_smooth を少し上げる |

---

## 3. inflation との関係（重要・ここを忘れると効かない）

`cost_travel_multiplier` は **costmap に“コストの勾配（坂）”があって初めて効く**。壁際と中央で青の濃淡が無いと、嫌う対象が無い＝中央に寄らない。つまり:

- **global_costmap の `inflation_layer` は必ず有効**にしておく（`plugins` に入っていること）。
- 中央寄せを強めたいときは、**Smac 側の `cost_travel_multiplier`** と **inflation 側の `cost_scaling_factor`（坂のなだらかさ）** の2段構えで調整する。
- ただし 80cm 通路では `inflation_radius` を盛りすぎると芯が消える（`nav2_guide.md` 04章）。**狭所: inflation_radius は控えめ＋ cost_travel_multiplier で中央寄せ**、が噛み合わせ。

NavFn と違い、Smac は弱くてもこの勾配をちゃんと読むので、inflation を 80cm 通路向けに控えめにしても中央を通れる。これが置き換えの旨み。

---

## 4. 動作確認（RViz）

1. Nav2 再起動後、同じゴールを与える。
2. **global の Path（緑線）**を表示。角のところで:
   - 以前 → 内側の壁をかすめていた
   - Smac後 → **通路中央を通り、角が丸くなっている**
3. なっていなければ `cost_travel_multiplier` を 2.0 → 3.0 → 4.0 と上げて再確認（1回に1つ・`nav2_guide.md` 10章 PHASE 4）。

これで線が直っても、**実機が青に突っ込んで止まる**のが残る場合はコントローラ側（DWB）の問題なので `nav2_guide.md` 10章 PHASE 3（`BaseObstacle.scale`↑ / `sim_time`↓ / RotationShim・MPPI）へ。プランナーとコントローラは別物（06章）。

---

## 5. つまずきポイント

| 症状 | 原因 / 対処 |
|---|---|
| 起動時に plugin ロード失敗 | `nav2_smac_planner` 未インストール（手順0）/ plugin 文字列のタイプミス（`nav2_smac_planner/SmacPlanner2D`） |
| 「failed to create plan」頻発 | costmap がまだ来ていない（map_server / global_costmap 起動順）/ `allow_unknown: false` で未知に阻まれる → 一旦 true |
| 計画が遅い・重い | `max_planning_time` を確認。広い地図なら `downsample_costmap: true` ＋ `downsampling_factor: 2`（ただし狭所は避ける） |
| 中央に寄らない | inflation の勾配が無い（手順3）/ `cost_travel_multiplier` が小さい |
| 角がカクカク | `smoother.w_smooth` を 0.3 → 0.4 へ |

---

## 6. ロールバック

元の NavFn ブロックをコメントで残しておけば一瞬で戻せる:

```yaml
    GridBased:
      plugin: "nav2_smac_planner/SmacPlanner2D"
      # ... Smac の設定 ...
    # --- 旧 NavFn（戻すときはこちらを有効化）---
    # GridBased:
    #   plugin: "nav2_navfn_planner/NavfnPlanner"
    #   tolerance: 0.5
    #   use_astar: false
    #   allow_unknown: true
```

---

## 参考

- [Smac Planner 2D — Nav2 Docs](https://docs.nav2.org/configuration/packages/smac/configuring-smac-2d.html)
- [nav2_smac_planner (Humble) パラメータ](https://docs.ros.org/en/humble/p/nav2_smac_planner/)
