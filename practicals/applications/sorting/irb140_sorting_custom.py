import numpy as np
from artelib.euler import Euler
from artelib.vector import Vector
from artelib.homogeneousmatrix import HomogeneousMatrix
from robots.abbirb140.abbirb140 import RobotABBIRB140
from robots.grippers import SuctionPad
from robots.objects import ReferenceFrame
from robots.simulation import Simulation
from robots.camera import Camera
import os
import time

os.system('cls')

def initialize_system():
    simulation = Simulation()
    simulation.start()

    frame = ReferenceFrame(simulation=simulation)
    frame.start()

    robot = RobotABBIRB140(simulation=simulation, frame=frame)
    robot.start()

    camera = Camera(simulation=simulation, resolution=1200, fov_degrees=25)
    camera.start(name='/IRB140/camera')

    suction = SuctionPad(simulation=simulation)
    suction.start()
    suction.suction_off()

    robot.set_TCP(HomogeneousMatrix(Vector([0, 0.0, 0.05]), Euler([0, 0, 0])))

    Tvc = HomogeneousMatrix(Vector([0, -0.05, 0.0]), Euler([0, 0, -np.pi / 2]))

    q = np.array([0, 0, 0, 0, np.pi / 2, 0])
    robot.moveAbsJ(q_target=q, precision=False, speed_factor=3.0)

    return simulation, robot, camera, suction, Tvc

def read_piece_id(robot, camera, position_read):
    to = Euler([0, np.pi, 0])

    robot.moveJ(target_position=position_read.pos(), target_orientation=to, speed_factor=2.0)

    aruco_size = 0.015
    id, Tca = camera.detect_closer_aruco(show=True, aruco_size=aruco_size)

    if id is None:
        print('NO SE DETECTO NINGUNA PIEZA')
        return None, None

    print('PIEZA DETECTADA - ID:', id)

    return id, Tca

def pick_piece(robot, suction, Tvc, Tca, piece_id):
    # 1. Obtener transformacion robot-ventosa
    q_current = robot.get_joint_positions()
    T_robot_ventosa = robot.directkinematics(q_current)

    # 2. Calcular transformacion robot-ArUco
    T_robot_aruco = T_robot_ventosa * Tvc * Tca

    # 3. Definir pose final de agarre
    if piece_id == 2:
        T_aruco_ventosa_pick = HomogeneousMatrix(Vector([0.07, 0, 0.06]),Euler([np.pi, 0, 0]))
    else:
        T_aruco_ventosa_pick = HomogeneousMatrix(Vector([0.046, 0, 0.06]),Euler([np.pi, 0, 0]))

    T_robot_ventosa_pick = T_robot_aruco * T_aruco_ventosa_pick

    position_pick = T_robot_ventosa_pick.pos()
    orientation_pick = T_robot_ventosa_pick.R().euler()[0]

    if piece_id == 0:
        position_pick[0] -= 0.05
        position_pick[2] -= 0.065

    elif piece_id == 2:
        position_pick[2] -= 0.09

    elif piece_id == 3:
        position_pick[0] -= 0.02
        position_pick[1] -= 0.035
        position_pick[2] -= 0.06

    elif piece_id == 4:
        position_pick[0] -= 0.04
        position_pick[1] -= 0.01
        position_pick[2] -= 0.06

    # 4. Definir posicion de aproximacion
    position_approach = position_pick.copy()
    position_approach[2] += 0.15

    # 5. Aproximar robot
    robot.moveJ(target_position=position_approach,target_orientation=orientation_pick, speed_factor=3)

    # 6. Bajar hasta la pieza
    robot.moveL(target_position=position_pick,target_orientation=orientation_pick, speed_factor=0.5)

    # 7. Activar ventosa y recoger pieza
    suction.suction_on()
    time.sleep(2)

    # 8. Levantar pieza
    robot.moveL(target_position=position_approach,target_orientation=orientation_pick, speed_factor=1.5)

    return orientation_pick

def place_piece(robot, suction, position, orientation):
    position_approach = position.pos().copy()
    position_approach[2] += 0.20

    robot.moveJ(target_position=position_approach,target_orientation=orientation, speed_factor=3)

    robot.moveL(target_position=position.pos(),target_orientation=orientation, speed_factor=0.5)

    suction.suction_off()
    time.sleep(3)

    robot.moveL(target_position=position_approach,target_orientation=orientation, speed_factor=3)

    print('PIEZA DEJADA CORRECTAMENTE')

def process_station(robot, camera, suction, Tvc, position_read, position_read_scale, pieces, station_name):
    print('\n==========', station_name, '==========')

    id_initial, Tca = read_piece_id(robot, camera, position_read)

    if id_initial is None:
        return

    if id_initial not in pieces:
        print('ID SIN DESTINO ASIGNADO:', id_initial)
        return

    piece = pieces[id_initial]
    print(piece['name'], 'DETECTADA - PRIMER DESTINO: BASCULA')

    orientation_pick = pick_piece(robot, suction, Tvc, Tca, id_initial)

    scale = Vector([-0.425, -0.4, piece['scale_z']])
    place_piece(robot, suction, scale, orientation_pick)

    id_scale, Tca = read_piece_id(robot, camera, position_read_scale)

    if id_scale is None:
        print('NO SE PUDO VOLVER A DETECTAR LA PIEZA EN LA BASCULA')
        return

    if id_scale != id_initial:
        print('EL ID DETECTADO EN LA BASCULA NO COINCIDE:', id_scale)
        return

    piece = pieces[id_scale]
    print(piece['name'], 'CONFIRMADA - DESTINO FINAL:', piece['destination'])

    orientation_pick = pick_piece(robot, suction, Tvc, Tca, id_scale)

    place_piece(robot, suction, piece['conveyor'], orientation_pick)

    print('PIEZA CLASIFICADA CORRECTAMENTE')


def sorting_operation():
    simulation, robot, camera, suction, Tvc = initialize_system()

    position_read_station_1 = Vector([0.4, -0.3, 0.6])
    position_read_station_2 = Vector([0.6, -0.3, 0.6])
    position_read_scale = Vector([-0.425, -0.35, 0.6])

    pieces = {
        0: {
            'name': 'CUADRO',
            'scale_z': 0.35,
            'destination': 'CINTA 1',
            'conveyor': Vector([0.1, -0.640, 0.11])
        },
        2: {
            'name': 'CASA',
            'scale_z': 0.39,
            'destination': 'CINTA 2',
            'conveyor': Vector([0.1, -0.430, 0.15])
        },
        3: {
            'name': 'L',
            'scale_z': 0.35,
            'destination': 'CINTA 3',
            'conveyor': Vector([0.1, 0.450, 0.11])
        },
        4: {
            'name': 'T',
            'scale_z': 0.35,
            'destination': 'CINTA 4',
            'conveyor': Vector([0.1, 0.640, 0.11])
        }
    }

    try:
        while True:
            process_station(
                robot, camera, suction, Tvc,
                position_read_station_1, position_read_scale,
                pieces, 'ESTACION 1'
            )

            process_station(
                robot, camera, suction, Tvc,
                position_read_station_2, position_read_scale,
                pieces, 'ESTACION 2'
            )

            print('\n========== NUEVO CICLO ==========')

    except KeyboardInterrupt:
        print('PROGRAMA DETENIDO POR EL USUARIO')

    finally:
        simulation.stop()


if __name__ == "__main__":
    sorting_operation()
