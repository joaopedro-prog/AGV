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
