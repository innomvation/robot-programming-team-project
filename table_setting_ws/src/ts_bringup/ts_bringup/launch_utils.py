"""ts_bringup launch 파일들이 같이 쓰는 도우미."""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource


def include_if_exists(package, launch_file, launch_arguments=None, condition=None):
    """다른 패키지의 launch 파일을 포함한다. 패키지나 파일이 없으면 경고만 남기고 건너뛴다.

    팀원 패키지가 아직 없어도 통합 launch가 멈추지 않게 하려는 것이다.
    """
    try:
        share = get_package_share_directory(package)
    except PackageNotFoundError:
        return LogInfo(msg=f'[ts_bringup] {package} 패키지가 없어서 건너뜀', condition=condition)

    path = os.path.join(share, 'launch', launch_file)
    if not os.path.exists(path):
        return LogInfo(msg=f'[ts_bringup] {package}/launch/{launch_file} 이 없어서 건너뜀',
                       condition=condition)

    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=list((launch_arguments or {}).items()),
        condition=condition,
    )
