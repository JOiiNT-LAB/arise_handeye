## ROS 2 Hand-Eye Calibration Package
Questo pacchetto ROS 2 fornisce un nodo Python per eseguire la calibrazione Hand-Eye (metodo AX=XB) utilizzando l'algoritmo di Tsai-Lenz. Permette di determinare la trasformazione fissa tra l'end-effector di un robot e una telecamera montata su di esso.

Il nodo si iscrive ai topic delle pose del robot e del marker, offre servizi per catturare le pose e per eseguire il processo di calibrazione. Il risultato della calibrazione è pubblicato come trasformazione statica TF2.


