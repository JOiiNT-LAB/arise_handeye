import rclpy
from rclpy.node import Node
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_srvs.srv import Empty
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml
import os
from ament_index_python.packages import get_package_share_directory # Necessario per trovare il percorso del pacchetto
#prova
def skew(v):
    """
    Converte un vettore 3D nella sua matrice asimmetrica (skew-symmetric).
    """
    if v.size != 3:
        raise ValueError("Il vettore in input deve avere 3 elementi")
    return np.array([
        [0, -v[2], v[1]],
        [v[2], 0, -v[0]],
        [-v[1], v[0], 0]
    ])

def hand_eye_calibration(robot_poses, marker_poses):
    """
    Calibrazione Hand-Eye AX = XB
    robot_poses: T_base^ee
    marker_poses: T_camera^marker
    ritorna: T_ee^camera
    """

    M = len(robot_poses)
    if M < 3:
        print("Servono almeno 3 pose")
        return None

    A_rot_list = []
    B_rot_list = []

    # =========================
    # ROTAZIONE
    # =========================
    for i in range(M):
        for j in range(i + 1, M):

            A_ij = np.linalg.inv(robot_poses[i]) @ robot_poses[j]

            # ⚠️ VERSIONE CONSIGLIATA
            B_ij = np.linalg.inv(marker_poses[i]) @ marker_poses[j]

            R_a = A_ij[:3, :3]
            R_b = B_ij[:3, :3]

            P_a = Rotation.from_matrix(R_a).as_rotvec()
            P_b = Rotation.from_matrix(R_b).as_rotvec()

            A_rot_list.append(skew(P_a + P_b))
            B_rot_list.append(P_b - P_a)

    A_rot = np.vstack(A_rot_list)
    B_rot = np.concatenate(B_rot_list)

    # ✔ soluzione robusta
    P_x, *_ = np.linalg.lstsq(A_rot, B_rot, rcond=None)

    R_x = Rotation.from_rotvec(P_x).as_matrix()

    # =========================
    # TRASLAZIONE
    # =========================
    A_trans_list = []
    B_trans_list = []

    for i in range(M):
        for j in range(i + 1, M):

            A_ij = np.linalg.inv(robot_poses[i]) @ robot_poses[j]
            B_ij = np.linalg.inv(marker_poses[i]) @ marker_poses[j]

            R_a = A_ij[:3, :3]   # ✔ FIX BUG
            t_a = A_ij[:3, 3]
            t_b = B_ij[:3, 3]

            A_trans_list.append(R_a - np.eye(3))
            B_trans_list.append(R_x @ t_b - t_a)

    A_trans = np.vstack(A_trans_list)
    B_trans = np.concatenate(B_trans_list)

    t_x, *_ = np.linalg.lstsq(A_trans, B_trans, rcond=None)

    # =========================
    # MATRICE FINALE
    # =========================
    T_x = np.eye(4)
    T_x[:3, :3] = R_x
    T_x[:3, 3] = t_x

    return T_x


def pose_to_matrix(pose):
    """Converte un messaggio geometry_msgs/Pose in una matrice 4x4 di NumPy."""
    q = pose.orientation
    position = np.array([pose.position.x, pose.position.y, pose.position.z])
    rotation_matrix = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    
    transform_matrix = np.eye(4)
    transform_matrix[:3, :3] = rotation_matrix
    transform_matrix[:3, 3] = position
    return transform_matrix

def matrix_to_transform_stamped(matrix, stamp, frame_id, child_frame_id):
    """Converte una matrice 4x4 in un messaggio TransformStamped."""
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = frame_id
    t.child_frame_id = child_frame_id
    
    translation = matrix[:3, 3]
    t.transform.translation.x = translation[0]
    t.transform.translation.y = translation[1]
    t.transform.translation.z = translation[2]
    
    quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    t.transform.rotation.x = quat[0]
    t.transform.rotation.y = quat[1]
    t.transform.rotation.z = quat[2]
    t.transform.rotation.w = quat[3]
    return t

## --- FUNZIONE MODIFICATA PER IL DOPPIO SALVATAGGIO YAML ---
def save_calibration_to_yaml(transform_stamped: TransformStamped, node: Node):
    """
    Salva i dati di trasformazione in due posizioni:
    1. Nella directory 'share/config' del pacchetto ROS 2.
    2. In una cartella 'calibration_results' direttamente nel ros2_ws.
    :param transform_stamped: Il messaggio TransformStamped da salvare.
    :param node: Il nodo ROS 2 per accedere al logger e al percorso del pacchetto.
    """
    translation = transform_stamped.transform.translation
    rotation = transform_stamped.transform.rotation

    calibration_data = {
        'parent_frame_id': transform_stamped.header.frame_id,
        'child_frame_id': transform_stamped.child_frame_id,
        'translation': {
            'x': float(translation.x),
            'y': float(translation.y),
            'z': float(translation.z)
        },
        'rotation': {
            'x': float(rotation.x),
            'y': float(rotation.y),
            'z': float(rotation.z),
            'w': float(rotation.w)
        }
    }

    # --- PRIMO SALVATAGGIO: Nella directory 'share/config' del pacchetto ---
    try:
        # Assicurati che 'hand_eye_calibration_node' sia il NOME VERO del tuo pacchetto ROS 2
        pkg_name = 'hand_eye_calibration_ros2' # SOSTITUISCI CON IL NOME VERO DEL TUO PACCHETTO!
        pkg_share_dir = get_package_share_directory(pkg_name)
        config_dir_pkg = os.path.join(pkg_share_dir, 'config')
        os.makedirs(config_dir_pkg, exist_ok=True)
        
        yaml_file_path_pkg = os.path.join(config_dir_pkg, 'hand_eye_calibration_pkg_share.yaml') # Nome specifico per distinguere

        with open(yaml_file_path_pkg, 'w') as f:
            yaml.dump(calibration_data, f, default_flow_style=False)
        node.get_logger().info(f"Calibrazione salvata in (pkg share): {yaml_file_path_pkg}")
    except Exception as e:
        node.get_logger().error(f"Errore durante il salvataggio del file YAML in pkg share: {e}")

    # --- SECONDO SALVATAGGIO: In una cartella 'calibration_results' nel ros2_ws ---
    try:
        home_dir = os.path.expanduser("~")
        ros2_ws_dir = os.path.join(home_dir, 'ros2_ws') # Assumi che il workspace sia ~/ros2_ws
        results_dir_ws = os.path.join(ros2_ws_dir, 'calibration_results')
        os.makedirs(results_dir_ws, exist_ok=True)
        
        yaml_file_path_ws = os.path.join(results_dir_ws, 'hand_eye_calibration_ws_results.yaml') # Nome specifico per distinguere

        with open(yaml_file_path_ws, 'w') as f:
            yaml.dump(calibration_data, f, default_flow_style=False)
        node.get_logger().info(f"Calibrazione salvata in (ws results): {yaml_file_path_ws}")
    except Exception as e:
        node.get_logger().error(f"Errore durante il salvataggio del file YAML in ws results: {e}")

class HandEyeCalibratorNode(Node):
    def __init__(self):
        super().__init__('hand_eye_calibrator_python')
        
        # Liste per memorizzare le pose per la calibrazione
        self.robot_poses_mat = []
        self.marker_poses_mat = []
        
        self.latest_robot_pose = None
        self.latest_marker_pose = None

        # Broadcaster per pubblicare il risultato finale
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # Subscribers #d a modifcare
        self.robot_pose_sub = self.create_subscription(
            PoseStamped, '/ur10e_fk_pose', self.robot_pose_callback, 10)
        self.marker_pose_sub = self.create_subscription(
            PoseStamped, '/aruco_single/pose', self.marker_pose_callback, 10)
            
        # Service Servers
        self.take_pose_srv = self.create_service(
            Empty, '/calibration_take_pose', self.take_pose_callback)
        self.calibrate_srv = self.create_service(
            Empty, '/calibrate', self.calibrate_callback)
            
        self.get_logger().info("Nodo di calibrazione Hand-Eye (Python) avviato.")
        self.get_logger().info("Servizi disponibili: /calibration_take_pose e /calibrate")

    def robot_pose_callback(self, msg):
        self.latest_robot_pose = msg

    def marker_pose_callback(self, msg):
        self.latest_marker_pose = msg

    def take_pose_callback(self, request, response):
        if self.latest_robot_pose and self.latest_marker_pose:
            robot_mat = pose_to_matrix(self.latest_robot_pose.pose)
            marker_mat = pose_to_matrix(self.latest_marker_pose.pose)
            
            self.robot_poses_mat.append(robot_mat)
            self.marker_poses_mat.append(marker_mat)
            
            self.get_logger().info(f"Pose #{len(self.robot_poses_mat)} catturata con successo.")
        else:
            self.get_logger().warn("Impossibile catturare la posa: uno o entrambi i topic non hanno ancora pubblicato dati.")
        return response

    def calibrate_callback(self, request, response):
        self.get_logger().info("Avvio della calibrazione...")
        
        if len(self.robot_poses_mat) < 3:
            self.get_logger().error(f"Calibrazione fallita. Necessarie almeno 3 pose, ma ne sono state raccolte {len(self.robot_poses_mat)}.")
            return response
            
        # Esegui la calibrazione
        T_EE_to_cam = hand_eye_calibration(self.robot_poses_mat, self.marker_poses_mat)
        
        if T_EE_to_cam is not None:
            self.get_logger().info("Calibrazione completata con successo!")
            self.get_logger().info(f"Matrice di trasformazione (End-Effector -> Camera):\n{T_EE_to_cam}")
            
            # Pubblica la trasformazione come TF statica
            transform_stamped = matrix_to_transform_stamped(
                T_EE_to_cam,
                self.get_clock().now().to_msg(),
                'tool0',  # Assicurati che questo sia il frame corretto del tuo EE
                'camera_color_optical_frame' # E il frame della camera

            )

            self.tf_static_broadcaster.sendTransform(transform_stamped)
                        # --- AGGIUNGI QUI IL SALVATAGGIO SU FILE YAML ---
            save_calibration_to_yaml(transform_stamped, self)
            # ------------------------------------------------
            self.get_logger().info("Trasformazione pubblicata su /tf_static.")
        else:
            self.get_logger().error("La funzione di calibrazione non ha restituito un risultato.")
            
        return response

def main(args=None):
    rclpy.init(args=args)
    node = HandEyeCalibratorNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()