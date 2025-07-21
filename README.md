## ROS 2 Hand-Eye Calibration Package
Questo pacchetto ROS 2 fornisce un nodo Python per eseguire la calibrazione Hand-Eye (metodo AX=XB) utilizzando l'algoritmo di Tsai-Lenz. Permette di determinare la trasformazione fissa tra l'end-effector di un robot e una telecamera montata su di esso.

Il nodo si iscrive ai topic delle pose del robot e del marker, offre servizi per catturare le pose e per eseguire il processo di calibrazione. Il risultato della calibrazione è pubblicato come trasformazione statica TF2.

### Requisiti:
- ROS 2 (Humble Hawksbill o successivo raccomandato)
- Python 3
- Pacchetti Python: numpy, scipy (per scipy.spatial.transform.Rotation), PyYAML
- Pacchetti ROS 2: rclpy, geometry_msgs, std_srvs, tf2_ros
   ```bash
  mkdir -p ~/ros2_ws/src
  cd ~/ros2_ws/src
  git clone <URL_DEL_TUO_REPOSITORY_GITHUB> hand_eye_calibration_pkg # Sostituisci con l'URL reale
  ```

   ```bash
  cd ~/ros2_ws
  colcon build --packages-select hand_eye_calibration_pkg
```
