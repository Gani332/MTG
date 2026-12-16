# Robot assembly

The ZIP contains the assembled OBJ model, its MTL and source manifest, an annotated rear-deck view, and a local interactive viewer. Extract the ZIP and open `orkar-assembly.obj` in FreeCAD with the MTL beside it.

For the same interactive view, run this inside the extracted folder:

```sh
python3 -m http.server 8764 --bind 127.0.0.1 --directory viewer
```

Open http://127.0.0.1:8764/ and select **Rear IMU**. Orange rings identify the two forwardmost carrier-to-chassis screw locations beside the rear vent. CAD centre spacing is 44 mm. The fastener thread and length have not been measured.

The front assembly uses the Gazebo camera bracket (CamerMount.stl), AprilTag box (tagMount.stl), D455 housing and the MoCap marker plate (Fusion "OptiTrack Mount Simple"). Revised 2026-12-07 against photographs of the robot: the bracket, box and camera move as one unit, 44 mm further forward than the first version, so the bracket backplate's front face sits on the top plate's front corner (x = 146 mm from the wheel centre). The plate's rounded nose reaches x = 155.6 mm underneath it. The marker plate is a 200 mm disc centred on the box, with a 94.75 mm square boss slotted 8 mm into the box. Marker posts are not modelled because their heights differ per robot. Nominal positions forward of the wheel centre: AprilTag box and plate centre 126 mm, D455 front face 172 mm. `orkar-assembly.json` records these with the evidence. The rear PCB outline is the Adafruit MPU6050 fit reference from the viewer export. The fleet uses an external ISM330DHCX. Use the rear view for mechanical placement only. The sensor origin, axes and camera-to-IMU transform need the robot's calibration.

The chassis is derived from Elephant Robotics myAGV CAD. The PCB outline is derived from Adafruit's MPU6050 board design. The Adafruit and Three.js license files are included.

Rendered checks: `assembly_views.png` (side and top) and `assembly_3d.png`.
