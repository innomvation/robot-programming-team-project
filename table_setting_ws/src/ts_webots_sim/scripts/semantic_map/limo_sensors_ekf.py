"""Webots 플러그인: webots_ros2_limo limo_sensors 와 같고, odom -> base_link TF 만 내지 않는다 (11/18 물체 지도 모드).

실물 LIMO 는 limo_base 가 /odom 토픽을 내고, odom -> base_link TF 는 robot_localization EKF 가 낸다 (limo_sensors.py 머리 주석).
시뮬도 같은 구조로 하려고 TF 만 끄고 EKF(config/semmap/ekf.yaml) 가 /odom(바퀴) + /imu 를 합쳐 TF 를 내게 한다.
limo_ws 의 원본 파일은 고치지 않는다 (상속해서 TF 보내는 객체만 바꿈).
"""
from webots_ros2_limo.limo_sensors import LimoSensors


class _NoTF:
    def sendTransform(self, *args, **kwargs):
        pass


class LimoSensorsEkf(LimoSensors):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        self._LimoSensors__odom_tf = _NoTF()
