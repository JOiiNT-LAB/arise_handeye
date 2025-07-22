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
  colcon build --packages-select hand_eye_calibration_pkg```
  ```


Controlla il file HandEyeCalibratorNode.py per assicurarti che i topic sottoscritti per la posa del robot ```/ur10e_fk_pose``` e 
la posa del marker ```/aruco_single/pose``` corrispondano correttamente a ciò che i tuoi nodi robot e ArUco stanno pubblicando.
#### NB: ```/ur10e_fk_pose```  è il nodo utilizzato per estrarre la posizione del EE, con altri robot potrebbero avere dei nomi diversi









   
### Nodi da lanciare
per la realsense
```bash
ros2 launch realsense2_camera rs_launch.py
```
Specifico per un certo tipo di marker
```bash
ros2 launch aruco_ros single.launch.py     image_topic:=/camera/camera/color/image_raw     camera_info_topic:=/camera/camera/color/camera_info     marker_size:=0.15     marker_id:=257     camera_frame:=camera_color_optical_frame
```

### Processo di Calibrazione
La calibrazione è un processo in due fasi:

#### Fase 1: Cattura delle Pose
Per ottenere una calibrazione affidabile, sono necessarie almeno 3 pose distinte. Più pose (e più varie sono le configurazioni spaziali) portano generalmente a risultati migliori.

Sposta il robot in una posizione dove il marker è visibile e stabile per la telecamera.

Richiama il servizio take_pose dal terminale:

   ```bash

ros2 service call /calibration_take_pose std_srvs/srv/Empty {}
```
Il nodo stamperà un messaggio di successo o avviso.

Ripeti i passi 1 e 2 almeno 3 volte, spostando il robot in posizioni significativamente diverse tra una cattura e l'altra. Evita movimenti lineari o rotazioni su un solo asse; cerca di coprire un buon range di movimento.




#### Fase 2: Esecuzione della Calibrazione
Una volta catturato un numero sufficiente di pose, puoi avviare la calibrazione:

Richiama il servizio calibrate:

   ```bash


ros2 service call /calibrate std_srvs/srv/Empty {}
```

Il nodo eseguirà l'algoritmo di calibrazione Hand-Eye. Se la calibrazione ha successo, stamperà la matrice di trasformazione risultante ```tool0``` nel terminale e la pubblicherà come trasformazione statica TF2.

```

[INFO] [hand_eye_calibrator_python]: Calibrazione completata con successo!
[INFO] [hand_eye_calibrator_python]: Matrice di trasformazione (End-Effector -> Camera):
[[X.XXX Y.YYY Z.ZZZ W.WWW]
 [A.AAA B.BBB C.CCC D.DDD]
 [E.EEE F.FFF G.GGG H.HHH]
 [0.000 0.000 0.000 1.000]]
[INFO] [hand_eye_calibrator_python]: Trasformazione pubblicata su /tf_static.
[INFO] [hand_eye_calibrator_python]: Pose raccolte resettate.
```

Salvataggio su File YAML (Doppio Salvataggio): I dati della trasformazione verranno salvati in due posizioni:

Directory share del Pacchetto: Situata in ```install/<il_tuo_nome_pacchetto>/share/<il_tuo_nome_pacchetto>/config/hand_eye_calibration_pkg_share.yaml``` 
Questa posizione è ideale per la distribuzione del tuo pacchetto.

Directory calibration_results del Workspace: Situata in ```~/ros2_ws/calibration_results/hand_eye_calibration_ws_results.yaml``` (assumendo che il tuo workspace sia ```~/ros2_ws```). 
Questa è comoda per l'accesso diretto e il debug.

