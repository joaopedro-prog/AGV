# Catálogo de Tópicos, Serviços e Parâmetros ROS 2
**Versão:** 1.0 (Congelada na Fase 0)  
**Status:** Congelado / Mandatório  
**Autores:** Agent-Coordinator & Agent-QA-Safety-Auditor  

---

## 1. Topologia de Tópicos de Velocidade (`twist_mux`)

A arbitragem de movimento segue estritamente a configuração de prioridades definida em `src/agv_description/config/twist_mux.yaml`:

| Tópico | Tipo de Mensagem | Prioridade | Timeout | Origem | Finalidade |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/cmd_vel_emergency` | `geometry_msgs/msg/Twist` | **255** | 0.5 s | Supervisor de Segurança / Dashboard | Parada de emergência por software e corte de movimento |
| `/cmd_vel_joy` | `geometry_msgs/msg/Twist` | **100** | 0.5 s | Teleoperação Joystick / Dashboard Virtual | Controle manual de operador humano com deadman switch |
| `/cmd_vel_line` | `geometry_msgs/msg/Twist` | **30** | 0.5 s | Nó seguidor de linha (`line_follower`) | Navegação autônoma guiada por visão |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | **10** | 0.5 s | Nav2 / Sistema Base / Standby | Navegação padrão de baixa prioridade |
| **`/diff_cont/cmd_vel_unstamped`** | `geometry_msgs/msg/Twist` | — | — | **Saída do `twist_mux`** | Comando arbitrado consumido pelo nó de atuadores (`serial_bridge` ou Gazebo) |

---

## 2. Tópicos de Telemetria e Diagnóstico

| Tópico | Tipo de Mensagem | Taxa Nominal | Origem | Finalidade |
| :--- | :--- | :--- | :--- | :--- |
| `/odom` | `nav_msgs/msg/Odometry` | 30 Hz | `serial_bridge` / Gazebo | Odometria calculada a partir dos encoders das rodas |
| `/scan` | `sensor_msgs/msg/LaserScan` | 10 Hz | `rplidar_ros` / Gazebo | Varredura de 360° do sensor LiDAR |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 15–20 Hz | `v4l2_camera` / Gazebo | Imagem crua (320x240 na RPi 3B) |
| `/agv/line_error` | `geometry_msgs/msg/Vector3` | 15–20 Hz | `line_detector` | Erro lateral normalizado [-1.0..+1.0] e flag de linha visível |
| `/agv/state` | `std_msgs/msg/String` | 10 Hz | `line_follower` / Supervisor | Estado atual da máquina de estados do AGV |
| `/agv/battery_voltage`| `std_msgs/msg/Float32` | 10 Hz | `sparkmax_driver` | Tensão média de barramento ($V_{\text{bus}}$) medida nos SPARK MAX |
| `/agv/hardware_status`| `std_msgs/msg/String` (JSON) | 5 Hz | `sparkmax_driver` / `serial_bridge` | Saúde consolidada dos 2 SPARK MAX USB e do hub ESP32 |
| `/agv/esp32_safety_status`| `std_msgs/msg/String` (JSON) | 10 Hz | `serial_bridge` | Estado do botão físico E-Stop e erros CRC16 do ESP32 |
| `/agv/motors_telemetry`| `std_msgs/msg/String` (JSON) | 20 Hz | `sparkmax_driver` | Telemetria completa individual dos 2 motores REV NEO + SPARK MAX |
| `/agv/obstacle_detected`| `std_msgs/msg/Bool` | 10 Hz | `serial_bridge` / LiDAR | Flag de obstáculo frontal ativo |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 30 Hz | `serial_bridge` (ESP32 MPU6050) | Acelerômetro e giroscópio 6-DOF lidos pelo ESP32 |

---

## 3. Serviços ROS 2

| Serviço | Tipo de Serviço | Servidor | Finalidade |
| :--- | :--- | :--- | :--- |
| `/agv/set_following` | `std_srvs/srv/SetBool` | `line_follower` | Habilita (true) ou desabilita (false) o seguidor de linha |
| `/agv/reset_emergency`| `std_srvs/srv/Trigger` | `sparkmax_driver` + `serial_bridge` | Rearme coordenado após E-Stop físico ou falha de driver |
| `/agv/clear_motor_faults`| `std_srvs/srv/Trigger` | `sparkmax_driver` | Limpa `Sticky Faults` nos dois controladores REV SPARK MAX |
| `/agv/identify_left_motor`| `std_srvs/srv/Trigger` | `sparkmax_driver` | Faz piscar o LED de identificação do SPARK MAX Esquerdo (CAN ID 1) |
| `/agv/identify_right_motor`| `std_srvs/srv/Trigger` | `sparkmax_driver` | Faz piscar o LED de identificação do SPARK MAX Direito (CAN ID 2) |
| `/agv/cmd_stop` | `std_srvs/srv/Trigger` | Supervisor | Solicita parada remota controlada do AGV |

---

## 4. Tópicos de Logística, Localização Híbrida e Missões (v2.0)

| Tópico | Tipo de Mensagem | Origem | Finalidade |
| :--- | :--- | :--- | :--- |
| `/agv/marker_detected` | `std_msgs/msg/String` (JSON) | `line_detector` | Tag ArUco detectada na linha (`{id, cx_norm, cy_norm, area, ts}`) |
| `/agv/branch_hint` | `std_msgs/msg/String` | `mission_manager` | Direção ativa em bifurcação (`CENTER`, `LEFT`, `RIGHT`) |
| `/agv/localization_status` | `std_msgs/msg/String` (JSON) | `agv_localizer` | Estado híbrido (`map_name, localized, current_node, next_node, edge_progress, remaining_m, x, y, yaw, last_marker_id, confidence, learning_active`) |
| `/agv/localization_command` | `std_msgs/msg/String` (JSON) | `dashboard_node` / CLI | Ações `set_node`, `learn_start`, `learn_stop` |
| `/agv/mission_status` | `std_msgs/msg/String` (JSON) | `mission_manager` | Estado da FSM, missão ativa, fila, `planned_path`, `current_target`, `wait_mode`, `wait_remaining_s` |
| `/agv/mission_command` | `std_msgs/msg/String` (JSON) | `dashboard_node` / CLI | Ações `dispatch`, `confirm`, `pause`, `resume`, `cancel`, `clear_queue` |
| `/agv/map_data` | `std_msgs/msg/String` (JSON) | `agv_localizer` | Definição completa do mapa ativo e lista `available_maps` |
| `/agv/map_command` | `std_msgs/msg/String` (JSON) | `dashboard_node` / CLI | Ações `select` e `save` de mapas topológicos |
| `/agv/mission_speed_scale` | `std_msgs/msg/Float32` | `mission_manager` | Fator multiplicador de velocidade (`0.25..1.0`) para desaceleração suave na aproximação da estação |
| `/agv/turn_trigger` | `std_msgs/msg/String` (JSON) | `line_detector` | Gatilho visual de ramo em T (`T90`) ou quina (`L90`) na ROI (`{side, kind, ratio, cy_norm, ts}`) |
| `/agv/maneuver_command` | `std_msgs/msg/String` (JSON) | `mission_manager` | Comando métrico de manobra dedicada (`TURN_90`, `TURN_180`) para `line_follower` |
| `/agv/line_mode_command` | `std_msgs/msg/String` (JSON) | `dashboard_node` | Troca dinâmica de modo de detecção (`white_line`, `dark_line`, `hsv`) |
| `/agv/line_mode_status` | `std_msgs/msg/String` (JSON) | `line_detector` | Modo de detecção atualmente ativo |
| `/agv/obstacle_config_command` | `std_msgs/msg/String` (JSON) | `dashboard_node` | Configura `stop_distance_m` e `stop_on_obstacle` em tempo real |
| `/agv/obstacle_config_status` | `std_msgs/msg/String` (JSON) | `line_follower` | Distância e status atuais de parada por obstáculo |
