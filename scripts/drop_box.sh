#!/usr/bin/env bash
# Aufruf: ~/drop_box.sh ZIEL_X ZIEL_Y [ABSTAND_M]
# Setzt eine 0.5 m Kiste ABSTAND_M vor den Roboter, auf die Linie zum Ziel (Map-Frame).
GX=$1; GY=$2; D=${3:-1.2}
cat > /tmp/test_box.sdf <<'SDF'
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="test_box">
    <static>true</static>
    <link name="link">
      <collision name="c"><geometry><box><size>0.3 0.3 0.5</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>0.3 0.3 0.5</size></box></geometry>
        <material><diffuse>1 0 0 1</diffuse></material></visual>
    </link>
  </model>
</sdf>
SDF
RX=$(timeout 5 ros2 topic echo /amcl_pose --once --field pose.pose.position.x | head -1)
RY=$(timeout 5 ros2 topic echo /amcl_pose --once --field pose.pose.position.y | head -1)
read BX BY < <(python3 -c "import math,sys; rx,ry,gx,gy,d=map(float,sys.argv[1:]); n=math.hypot(gx-rx,gy-ry) or 1.0; print(rx+d*(gx-rx)/n+13.38, ry+d*(gy-ry)/n-7.11)" "$RX" "$RY" "$GX" "$GY" "$D")
echo "Roboter (map): $RX, $RY  ->  Kiste (Welt): $BX, $BY"
gz service -s /world/museum_world/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "test_box" type: MODEL' >/dev/null 2>&1
gz service -s /world/museum_world/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 --req "sdf_filename: \"/tmp/test_box.sdf\", name: \"test_box\", pose: {position: {x: $BX, y: $BY, z: 0.25}}"
