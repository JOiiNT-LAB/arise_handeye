# Copyright 2026 JOiiNT-LAB
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import rclpy
from rclpy.node import Node
from rclpy.time import Time
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_srvs.srv import Empty
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml
import os
import time
from collections import deque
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

def modified_rodrigues_vector(R):
    """
    Vettore 2*sin(theta/2)*asse richiesto dalla formula di Tsai-Lenz/Park-Martin
    (skew(Pa+Pb) @ Px = Pb - Pa). NON è il rotation vector "grezzo" theta*asse
    (scipy .as_rotvec()): per angoli piccoli le due forme coincidono quasi, ma
    divergono sempre più al crescere dell'angolo (es. a 180° vale 2 invece di
    pi), introducendo un bias sistematico nella traslazione stimata proprio
    quando si usano le rotazioni ampie che rendono la calibrazione ben
    condizionata.
    """
    rotvec = Rotation.from_matrix(R).as_rotvec()
    theta = np.linalg.norm(rotvec)
    if theta < 1e-8:
        return rotvec
    axis = rotvec / theta
    return 2 * np.sin(theta / 2) * axis

# Smallest/largest singular value of the translation system. Rotations all about (nearly)
# one axis leave the translation along it unobservable: lstsq still answers, ~11 cm off in a
# synthetic test, and it was logged as a success. Varied poses give 0.5 and more.
MIN_ROTATION_SPREAD = 0.2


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

            # A_ij = inv(G_i) @ G_j; per AX=XB serve B_ij = M_i @ inv(M_j)
            # (accoppiamento consistente con A_ij), non inv(M_i) @ M_j.
            B_ij = marker_poses[i] @ np.linalg.inv(marker_poses[j])

            R_a = A_ij[:3, :3]
            R_b = B_ij[:3, :3]

            P_a = modified_rodrigues_vector(R_a)
            P_b = modified_rodrigues_vector(R_b)

            A_rot_list.append(skew(P_a + P_b))
            # Fattore 2: dalla derivazione via quaternioni di R_a@R_x=R_x@R_b,
            # skew(Pa+Pb)@Px = 2*cos(theta_x/2)*(Pb-Pa) con Px=2*sin(theta_x/2)*asse.
            # Dividendo per cos(theta_x/2) l'incognita diventa Px'=2*tan(theta_x/2)*asse
            # e l'equazione lineare risolvibile è skew(Pa+Pb)@Px' = 2*(Pb-Pa).
            B_rot_list.append(2 * (P_b - P_a))

    A_rot = np.vstack(A_rot_list)
    B_rot = np.concatenate(B_rot_list)

    # ✔ soluzione robusta
    P_x_prime, *_ = np.linalg.lstsq(A_rot, B_rot, rcond=None)

    # P_x_prime è nella forma 2*tan(theta/2)*asse (non 2*sin(theta/2)*asse come
    # Pa/Pb): va riportata a un vettore di rotazione standard theta*asse prima
    # di costruire R_x, altrimenti l'angolo di R_x risulta sbagliato.
    # |P_x_prime| = 2*tan(theta/2)  =>  theta = 2*arctan(|P_x_prime|/2)
    norm_px_prime = np.linalg.norm(P_x_prime)
    if norm_px_prime < 1e-8:
        P_x = P_x_prime
    else:
        theta_x = 2 * np.arctan(norm_px_prime / 2)
        P_x = (theta_x / norm_px_prime) * P_x_prime

    R_x = Rotation.from_rotvec(P_x).as_matrix()

    # =========================
    # TRASLAZIONE
    # =========================
    A_trans_list = []
    B_trans_list = []

    for i in range(M):
        for j in range(i + 1, M):

            A_ij = np.linalg.inv(robot_poses[i]) @ robot_poses[j]
            B_ij = marker_poses[i] @ np.linalg.inv(marker_poses[j])

            R_a = A_ij[:3, :3]   # ✔ FIX BUG
            t_a = A_ij[:3, 3]
            t_b = B_ij[:3, 3]

            A_trans_list.append(R_a - np.eye(3))
            B_trans_list.append(R_x @ t_b - t_a)

    A_trans = np.vstack(A_trans_list)
    B_trans = np.concatenate(B_trans_list)

    s = np.linalg.svd(A_trans, compute_uv=False)
    if s[-1] < MIN_ROTATION_SPREAD * s[0]:
        raise ValueError(
            f"pose troppo simili: le rotazioni sono quasi tutte attorno allo stesso asse "
            f"(indice {s[-1] / s[0]:.2f} < {MIN_ROTATION_SPREAD}). Aggiungi pose ruotate "
            f"anche attorno ad altri assi (inclina il polso, non solo il giunto 7).")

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

def transform_to_matrix(transform):
    """Converte un messaggio geometry_msgs/Transform in una matrice 4x4 di NumPy."""
    t = transform.translation
    q = transform.rotation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix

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
        pkg_name = 'arise_handeye'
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

        # Buffer/listener per correggere la TF finale rispetto alla radice
        # dell'albero della camera (vedi camera_root_frame più sotto).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Frame verso cui pubblicare la TF calibrata: DEVE essere la radice
        # dell'albero TF della camera (nessun altro genitore pubblicato altrove),
        # altrimenti si crea un secondo genitore per lo stesso frame e l'albero TF
        # si spacca in due tronconi scollegati. Il nodo aruco pubblica la posa del
        # marker nel frame ottico (es. camera_color_optical_frame), che ha già un
        # genitore pubblicato da realsense2_camera (camera_link -> ... -> optical):
        # qui si corregge la trasformazione calcolata per quell'offset noto, così
        # da poter agganciare la TF a camera_root_frame invece che al frame ottico.
        self.declare_parameter('camera_root_frame', 'camera_link')
        # Off by default: a stack that already publishes the installed calibration would
        # have it silently replaced by this unreviewed result in every running node.
        self.declare_parameter('publish_tf', False)
        self.publish_tf = self.get_parameter('publish_tf').value
        self.camera_root_frame = self.get_parameter('camera_root_frame').value

        # FK pose topic and end-effector frame, configurable because the frame changes
        # per robot: arise_arm_controller publishes /fk_pose for every robot, the frame
        # is the profile's end_effector_frame (tool0 on UR10e, panda_link8 on the real FR3).
        self.declare_parameter('robot_pose_topic', '/fk_pose')
        self.declare_parameter('ee_frame_id', 'tool0')
        robot_pose_topic = self.get_parameter('robot_pose_topic').value
        self.ee_frame_id = self.get_parameter('ee_frame_id').value

        # ------------------------------------------------------------------
        # Guardia sulla qualita' della cattura
        # ------------------------------------------------------------------
        # take_pose_callback accoppia l'ULTIMO messaggio di posa del braccio con
        # l'ULTIMO messaggio di posa del marker, senza sincronizzare i timestamp.
        # A braccio fermo va bene, ma se si cattura mentre il braccio si muove
        # (o si sta ancora assestando) la rilevazione del marker e' vecchia di
        # centinaia di ms per via della latenza della pipeline immagine: la
        # coppia risulta disallineata di centimetri e poche catture cosi'
        # rovinano l'intera calibrazione, senza nessun errore visibile.
        # Qui la cattura viene rifiutata se il braccio non e' fermo o se la
        # rilevazione del marker non e' fresca.
        self.declare_parameter('require_still', True)
        self.declare_parameter('still_window_s', 1.0)
        self.declare_parameter('still_tolerance_m', 0.0015)
        # Turning J7 alone moves the flange by ~0 mm but the camera view a lot: ~0.3 deg
        # shifts a marker 30 cm away by about the same 1.5 mm.
        self.declare_parameter('still_tolerance_deg', 0.3)
        self.declare_parameter('marker_max_age_s', 0.5)
        self.require_still = self.get_parameter('require_still').value
        self.still_window_s = self.get_parameter('still_window_s').value
        self.still_tolerance_m = self.get_parameter('still_tolerance_m').value
        self.still_tolerance_deg = self.get_parameter('still_tolerance_deg').value
        self.marker_max_age_s = self.get_parameter('marker_max_age_s').value

        self._ee_history = deque(maxlen=200)
        self._marker_rx_time = None

        # Subscribers
        self.robot_pose_sub = self.create_subscription(
            PoseStamped, robot_pose_topic, self.robot_pose_callback, 10)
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
        p, q = msg.pose.position, msg.pose.orientation
        self._ee_history.append((time.time(), np.array([p.x, p.y, p.z]),
                                 np.array([q.x, q.y, q.z, q.w])))

    def marker_pose_callback(self, msg):
        self.latest_marker_pose = msg
        self._marker_rx_time = time.time()

    def _capture_blocked_reason(self):
        """Perche' la cattura non e' affidabile adesso (None se va bene)."""
        if not self.require_still:
            return None

        age = time.time() - (self._marker_rx_time or 0.0)
        if age > self.marker_max_age_s:
            return (f"il marker non e' visibile adesso (ultima rilevazione "
                    f"{age:.1f} s fa, massimo {self.marker_max_age_s:.1f} s)")

        recent = [(p, q) for (t, p, q) in self._ee_history
                  if time.time() - t <= self.still_window_s]
        if len(recent) < 5:
            return (f"pochi dati sulla posa del braccio negli ultimi "
                    f"{self.still_window_s:.1f} s: attendi un istante")

        spread = max(float(np.linalg.norm(a - b)) for a, _ in recent for b, _ in recent)
        if spread > self.still_tolerance_m:
            return (f"il braccio si sta ancora muovendo ({spread * 1000:.1f} mm "
                    f"negli ultimi {self.still_window_s:.1f} s, tolleranza "
                    f"{self.still_tolerance_m * 1000:.1f} mm): fermalo e riprova")
        # Angle between two unit quaternions: 2 * acos(|q1 . q2|).
        dots = [abs(float(np.dot(a, b))) for _, a in recent for _, b in recent]
        turn = float(np.degrees(2.0 * np.arccos(min(1.0, min(dots)))))
        if turn > self.still_tolerance_deg:
            return (f"the arm is still turning ({turn:.2f} deg in the last "
                    f"{self.still_window_s:.1f} s, tolerance {self.still_tolerance_deg:.1f} "
                    f"deg): stop it and retry")
        return None

    def take_pose_callback(self, request, response):
        if not (self.latest_robot_pose and self.latest_marker_pose):
            self.get_logger().warn("Impossibile catturare la posa: uno o entrambi i topic non hanno ancora pubblicato dati.")
            return response

        blocked = self._capture_blocked_reason()
        if blocked is not None:
            self.get_logger().warn(
                f"POSA NON CATTURATA: {blocked}. "
                f"(Catture valide finora: {len(self.robot_poses_mat)})")
            return response

        robot_mat = pose_to_matrix(self.latest_robot_pose.pose)
        marker_mat = pose_to_matrix(self.latest_marker_pose.pose)

        self.robot_poses_mat.append(robot_mat)
        self.marker_poses_mat.append(marker_mat)

        self.get_logger().info(f"Pose #{len(self.robot_poses_mat)} catturata con successo.")
        return response

    def calibrate_callback(self, request, response):
        self.get_logger().info("Avvio della calibrazione...")
        
        if len(self.robot_poses_mat) < 3:
            self.get_logger().error(f"Calibrazione fallita. Necessarie almeno 3 pose, ma ne sono state raccolte {len(self.robot_poses_mat)}.")
            return response
            
        # Esegui la calibrazione
        try:
            T_EE_to_cam = hand_eye_calibration(self.robot_poses_mat, self.marker_poses_mat)
        except ValueError as e:
            self.get_logger().error(f"Calibrazione rifiutata: {e}")
            return response
        
        if T_EE_to_cam is not None:
            self.get_logger().info("Calibrazione completata con successo!")
            self.get_logger().info(f"Matrice di trasformazione (End-Effector -> Camera):\n{T_EE_to_cam}")

            # T_EE_to_cam è espressa rispetto al frame ottico da cui aruco legge
            # la posa del marker (es. camera_color_optical_frame). Quel frame ha
            # già un genitore pubblicato da realsense2_camera (camera_link -> ...),
            # quindi pubblicare la TF calibrata direttamente su di esso gli darebbe
            # un secondo genitore e spaccherebbe l'albero TF in due tronconi
            # scollegati. Si corregge la matrice per l'offset noto e si pubblica
            # verso camera_root_frame (radice dell'albero della camera) invece.
            camera_optical_frame = self.latest_marker_pose.header.frame_id
            child_frame_id = camera_optical_frame
            T_EE_to_child = T_EE_to_cam

            if camera_optical_frame != self.camera_root_frame:
                try:
                    tf_root_to_optical = self.tf_buffer.lookup_transform(
                        self.camera_root_frame, camera_optical_frame, Time())
                    T_root_to_optical = transform_to_matrix(tf_root_to_optical.transform)
                    T_EE_to_child = T_EE_to_cam @ np.linalg.inv(T_root_to_optical)
                    child_frame_id = self.camera_root_frame
                except (LookupException, ConnectivityException, ExtrapolationException) as e:
                    self.get_logger().warn(
                        f"Impossibile correggere la TF verso '{self.camera_root_frame}' "
                        f"({e}); pubblico direttamente su '{camera_optical_frame}' "
                        "(attenzione: potrebbe creare un albero TF scollegato se "
                        "quel frame ha già un genitore pubblicato altrove)."
                    )

            # Pubblica la trasformazione come TF statica
            transform_stamped = matrix_to_transform_stamped(
                T_EE_to_child,
                self.get_clock().now().to_msg(),
                self.ee_frame_id,
                child_frame_id
            )

            save_calibration_to_yaml(transform_stamped, self)
            if self.publish_tf:
                self.tf_static_broadcaster.sendTransform(transform_stamped)
                self.get_logger().info("Trasformazione pubblicata su /tf_static.")
            else:
                self.get_logger().info(
                    "Trasformazione NON pubblicata su /tf_static (publish_tf:=false): "
                    "e' solo nel file YAML finche' non viene installata.")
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