#!/usr/bin/env python3
"""Ejecutar en Ubuntu/ROS 2. Envia seis angulos; compara respuesta FPGA."""
import time
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray

# Referencias redondeadas a 3 decimales suministradas por el usuario (tool0).
REFS = {
(0,-50,80,0,-30,0): [[0,0,1,.367],[0,1,0,0],[-1,0,0,.308],[0,0,0,1]],
(0,0,0,0,0,0): [[0,0,1,.448],[0,1,0,0],[-1,0,0,.273],[0,0,0,1]],
(0,-90,0,0,0,0): [[1,0,0,0],[0,1,0,0],[0,0,1,.721],[0,0,0,1]],
(30,-45,60,0,-20,0): [[.075,-.5,.863,.342],[.044,.866,.498,.197],[-.996,0,.087,.351],[0,0,0,1]],
}

def main():
    try:
        from fkine_functions import fkine_hartech
    except ImportError:
        fkine_hartech = None
    rclpy.init(); node=rclpy.create_node('hartech_q_cmd_publisher')
    pub=node.create_publisher(Float64MultiArray,'/q_cmd',10)
    received=[]
    def callback(msg):
        if len(msg.data)==22:
            received.append(np.asarray(msg.data))
    sub=node.create_subscription(Float64MultiArray,'/fpga_fk_matrix',callback,10)
    print('Ingresa seis articulaciones en grados. Escribe salir para terminar.')
    try:
        while rclpy.ok():
            try:
                line=input('q[deg] > ').strip()
                if line.lower() in ('salir','exit','quit'): break
                deg=np.array([float(v) for v in line.split()])
                if deg.shape!=(6,) or not np.all(np.isfinite(deg)): raise ValueError('Seis valores finitos requeridos.')
            except ValueError as exc:
                print(exc); continue
            q=np.deg2rad(deg); deadline=time.monotonic()+5
            while (pub.get_subscription_count()==0 or sub.get_publisher_count()==0) and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.1)
            if pub.get_subscription_count()==0 or sub.get_publisher_count()==0:
                print('Bridge no descubierto. Revisa ROS_DOMAIN_ID, DDS y red.'); continue
            received.clear(); pub.publish(Float64MultiArray(data=q.tolist()))
            deadline=time.monotonic()+5; result=None
            while rclpy.ok() and time.monotonic()<deadline and result is None:
                rclpy.spin_once(node,timeout_sec=.1)
                for item in received:
                    if np.allclose(item[:6],q,rtol=0,atol=1e-12):
                        result=item[6:].reshape(4,4); break
            if result is None:
                print('Sin respuesta FPGA. Revisa consola Kria.'); continue
            print('T FPGA (TCP):\n',np.round(result,6))
            ref = None
            if fkine_hartech is not None:
                try: ref=np.array(fkine_hartech(q),dtype=float)
                except Exception as exc: print('Referencia Python no disponible:',exc)
            if ref is None and tuple(deg) in REFS:
                ref=np.array(REFS[tuple(deg)],dtype=float)
                print('Referencia aproximada: matriz de consola a 3 decimales.')
            if ref is not None:
                tcp=ref.copy(); tcp[:3,3]+=0.100*ref[:3,2]
                print('T CPU (TCP):\n',np.round(tcp,6))
                print(f'Error posicion TCP: {1000*np.linalg.norm(result[:3,3]-tcp[:3,3]):.6f} mm')
                print(f'Error maximo componente R: {np.max(np.abs(result[:3,:3]-tcp[:3,:3])):.8f}')
                print('Posicion FPGA convertida a tool0:',np.round(result[:3,3]-.100*result[:3,2],6))
            else:
                print('Sin referencia CPU para estos angulos; usa test_forward_kinematic.')
    except (KeyboardInterrupt,EOFError): pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
