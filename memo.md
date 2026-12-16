# 写真から文字起こし。「# 要確認」は写真がぼやけて数値が読みにくかった箇所
# 「# --- 写真なし ---」は写っていなかった行

amcl: # ドリフトしないように
  ros__parameters:
    use_sim_time: False
    alpha1: 0.05
    alpha2: 0.05
    alpha3: 0.05
    alpha4: 0.05
    alpha5: 0.05
    base_frame_id: "base_link"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 10.0
    laser_min_range: -1.0
    laser_model_type: "likelihood_field"
    max_beams: 40
    max_particles: 1000 # 要確認
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.05
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 2
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 0.5
    sigma_hit: 0.2
    tf_broadcast: true
    transform_tolerance: 1.0
    update_min_a: 0.2
    update_min_d: 0.25
    z_hit: 0.5
    z_max: 0.05
    z_rand: 0.5
    z_short: 0.05
    scan_topic: scan

# --- 写真なし（L42〜107: bt_navigator など） ---

bt_navigator_navigate_to_pose_rclcpp_node:
  ros__parameters:
    # --- 写真なし（L110） ---

controller_server:
  ros__parameters:
    use_sim_time: False
    controller_frequency: 5.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.3
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]

    # Progress checker parameters
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
    # Goal checker parameters
    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.05
      yaw_goal_tolerance: 0.3
    # DWB parameters
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"

      # 基本設定（コメント文字が判読困難）
      desired_linear_vel: 0.1

      # Lookahead
      use_velocity_scaled_lookahead_dist: false
      lookahead_dist: 0.30
      min_lookahead_dist: 0.28 # 要確認
      max_lookahead_dist: 0.9
      lookahead_time: 1.5

      # カーブによる速度調整
      use_fixed_curvature_lookahead: true
      curvature_lookahead_dist: 0.3
      use_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.5
      regulated_linear_scaling_min_speed: 0.3

      # 障害物付近での速度調整
      use_cost_regulated_linear_velocity_scaling: false
      cost_scaling_dist: 0.3
      cost_scaling_gain: 1.0
      min_distance_to_obstacle: 0.1

      # ゴール付近
      min_approach_linear_velocity: 0.1
      approach_velocity_scaling_dist: 0.01 # 要確認


      # その場旋回
      use_rotate_to_heading: true
      rotate_to_heading_angular_vel: 0.8
      rotate_to_heading_min_angle: 0.55 # 要確認

      # 後退
      allow_reversing: false

      # 衝突判定
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0

      # TF
      transform_tolerance: 0.1

local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 2.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: False
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.20
      # plugins: ["voxel_layer", "inflation_layer"]
      plugins: ["static_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.35
        # inflation_radius: 0.01
      voxel_layer:
        plugin: "nav2_costmap_2d::VoxelLayer"
        enabled: True
        publish_voxel_map: True
        origin_z: 0.0
        z_resolution: 0.05
        z_voxels: 16
        max_obstacle_height: 2.0
        mark_threshold: 0
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: True
      always_send_full_costmap: True

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 2.0
      publish_frequency: 2.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: False
      robot_radius: 0.20
      resolution: 0.05
      rolling_window: false
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 2.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.0
          obstacle_min_range: 0.0
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: True
      inflation_layer:
        # --- 写真なし（L258〜269） ---

map_saver:
  ros__parameters:
    # --- 写真なし（L272〜276） ---

planner_server:
  ros__parameters:
    expected_planner_frequency: 30.0 # 要確認
    use_sim_time: False
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true

smoother_server:
  ros__parameters:
    use_sim_time: False
    smoother_plugins: ["simple_smoother"]
    simple_smoother:
      plugin: "nav2_smoother::SimpleSmoother"
      tolerance: 1.0e-10
      max_its: 1000
      do_refinement: True

behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "backup", "drive_on_heading", "assisted_teleop", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    backup:
      plugin: "nav2_behaviors/BackUp"
    drive_on_heading:
      plugin: "nav2_behaviors/DriveOnHeading"
    wait:
      plugin: "nav2_behaviors/Wait"
    assisted_teleop:
      plugin: "nav2_behaviors/AssistedTeleop"
    global_frame: odom
    # --- 写真なし（L316〜327） ---

waypoint_follower:
  ros__parameters:
    use_sim_time: False
    loop_rate: 20
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200

velocity_smoother:
  ros__parameters:
    use_sim_time: False
    smoothing_frequency: 20.0 # 要確認（30.0 の可能性）
    scale_velocities: False
    feedback: "OPEN_LOOP"
    max_velocity: [0.8, 0.0, 2.5]
    min_velocity: [-0.8, 0.0, -2.5]
    max_accel: [0.03, 0.0, 0.05] # 要確認
    max_decel: [-20.0, 0.0, -20.0]
    odom_topic: "odom"
    odom_duration: 0.05 # 要確認
    deadband_velocity: [0.0, 0.0, 0.0]
    velocity_timeout: 1.0

# =====================================================================
# トラブルシュート: 停止時に自己位置はOKなのにスキャンだけヨー方向に回る
# =====================================================================
#
# ■ 症状
#   - 走行中はライダー/実世界/事前マップがだいたい整合
#   - 停止した瞬間にズレる。ズレるのはヨー(向き)だけ、位置はほぼ合う
#   - ズレの向きは一定ではない
#   - 本体(base_link)の自己位置・向きは正しい。壁を見てるスキャンだけが
#     ロボットを中心に回って壁に乗らない
#
# ■ 切り分けの要点
#   スキャンがロボット中心に回る = 犯人は AMCL(map->odom)ではない。
#   エラーは次のどちらかに局在:
#     (1) base_link -> レーザフレームの静的TF(取り付けヨー)
#     (2) スキャンに使われる時刻(header.stamp) = 時刻同期のズレ
#   → AMCLパラメータいじりは的外れ。センサ取り付け角か時刻同期を見る。
#
# ---------------------------------------------------------------------
# 手順
# ---------------------------------------------------------------------
#
# STEP 0. 準備(観察方法を固定)
#   - RViz: Fixed Frame = map、LaserScan の Decay Time = 0
#   - RobotModel と Map を表示
#   - 停止した瞬間のスキャンの「壁からのズレ角と向き」を毎回メモできる状態に
#
# STEP 1. スキャンの時刻遅延を測る
#     ros2 topic delay /scan
#   - 遅延(avg)をメモ。50ms超なら要注意
#     (0.8rad/s旋回で 0.8 x 0.05 = 0.04rad ≒ 2.3°)
#
# STEP 2. 取り付けTF(base -> レーザ)を確認
#     ros2 run tf2_ros tf2_echo base_link <laser_frame>
#   - 出てきた yaw が、LiDAR の実際の取り付け向きと一致してるか
#   - <laser_frame> は laser / lidar_link / base_scan など実名に置換
#
# STEP 3. 停止ごとのズレの「再現性」を見る 【ここで分岐】
#   右旋回・左旋回・直進、それぞれで止めてズレを記録:
#     - 毎回ほぼ同じ角度・同じ向きにズレる → 取り付けTFのyawズレ  → STEP 4A
#     - ズレ角/向きが毎回違う(直前の動きに依存) → 時刻ズレ       → STEP 4B
#
# STEP 4A.(一定ズレ)取り付けTFを直す
#   - URDF または static_transform_publisher の LiDAR の rpy(特に yaw)を
#     実測ズレ角ぶん補正
#   - ros2 run tf2_ros tf2_echo base_link <laser_frame> で反映確認
#   - RViz で停止時にスキャンが壁に乗るか再確認
#
# STEP 4B.(毎回違う)時刻同期を直す
#   1. 実機なので全ノード use_sim_time: False で統一(この構成はOK)
#   2. LiDARドライバがセンサ実測時刻でスタンプしてるか(受信時刻でなく)
#   3. PCが複数ある場合: NTP/chrony で時刻同期(ここが原因なことが多い)
#        chronyc tracking      # オフセット確認
#   4. 直したら AMCL の transform_tolerance: 1.0 → 0.2〜0.3 に下げる
#
# STEP 5. 補助(どちらの分岐でも効く)
#   - max_beams: 40 → 90〜180(ヨー推定が安定、補正ジャンプ縮小)
#   - rotate_to_heading_angular_vel: 0.8 → 0.4(旋回中の歪み・時刻ズレ由来
#     の誤差を半減)
#
# STEP 6. 確認
#   - 右/左/直進で止めて、スキャンが毎回壁に乗るか再チェック
#   - ros2 run tf2_ros tf2_echo map odom で停止前後のジャンプが小さくなったか
#
# まず STEP 1〜3 をやって、分岐(4A/4B)がどっちに出たかで確定させる。
# =====================================================================