# Compile le composant ekf_slam_arm via l'API Python de Vitis.
# Appele par campanha_q2.sh :  WORKSPACE=<workspace> vitis -s vitis_build.py
import os

import vitis

client = vitis.create_client()
client.set_workspace(path=os.environ["WORKSPACE"])
client.get_component(name="ekf_slam_arm").build()
vitis.dispose()
