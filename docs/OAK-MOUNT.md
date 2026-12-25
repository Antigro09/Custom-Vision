# OAK-D S2 mount for the 27-inch swerve base

The two measured distances are **10 inches horizontally** from the robot front to the front face of the upper tube and **15 inches vertically** from the top of the front rail to the top of the upper tube. Both dimensions end at the structure. The mount determines where the lens sits. Disregard the former camera’s image and tilt.

**For a front-mounted lens 1.5 inches forward and level with the top of the tube, start near 40° down.** That view is short. For seeing the rail and distant clusters together, first test an underslung CAD layout with the lens 1 inch behind the tube’s front face and 3.5 inches below its top, near **26° down**. Check for frame, cable and camera body interference before choosing this option.

[Adjust the lens position and see the sightlines in the interactive side view](oak-mount.html).

## Copy this into Claude

```text
Design and build a parametric, adjustable CAD mount for our team 1086 swerve base. Use the existing robot assembly if available. Include the actual Luxonis OAK-D S2 fixed-focus USB camera (A00566, standard FOV) as a separate component. Use this official S2 STEP file
https://oak-files.fra1.cdn.digitaloceanspaces.com/OAK-D-S2/DM9098S2_enclosure.stp
and check the manufacturer's drawing and sensor layout
https://github.com/luxonis/oak-hardware/tree/master/DM9098_OAK-D-S2
https://docs.luxonis.com/hardware/products/oak-d-s2

Goal
In the full 1280 × 720 undistorted RGB image, I want the center of the top front edge of the chassis just visible at the very bottom, with as much view ahead as possible. Use row 704 of 0–719 as an initial target, 15 pixels above the bottom. Also give the absolute minimum pitch for row 719. Front means the roboRIO end with the blue corners. The target is the top leading edge of the front rail. If a raised bumper or other part blocks it, show the obstruction and calculate the visible edge separately.

Robot geometry
Use +X forward, +Y left, +Z up. Roll and yaw are zero. Positive pitch means the camera looks down from horizontal. The existing base is nominally 27 in front to back. The front face of the upper 2 × 1 in aluminum crossbar is 10 in (254 mm) behind the front of the robot, leaving 17 in to the rear from that same plane. The top surface of the upper crossbar is 15 in (381 mm) above the top surface of the front chassis rail. Both numbers are measured to the aluminum. Ignore the old stereo camera image and any earlier 15-inch horizontal setback. Center the RGB lens on the robot centerline. Verify which face and hole pattern the crossbar presents in the assembly. Keep unmeasured hole layout, tube orientation, material thickness, rail height and bumper offsets editable. Do not invent exact screw sizes, thread depths or tube hole spacings.

Solve pitch using the actual mounted optical center
Use the CAM_A RGB center of projection. If only the window center is available, label it as an approximation and keep the lens depth as an editable parameter. Include the bracket, housing, lens recess and rotation about the pivot exactly once. Let E be the horizontal RGB optical center offset from the FRONT face of the upper tube, positive FORWARD. Let Z be the vertical RGB center offset from the TOP surface of the upper tube, positive UP. With all distances in inches use D = 10 - E and H = 15 + Z. In mm use D = 254 - E and H = 381 + Z. Require D and H positive. The downward sightline angle is degrees(atan2(H,D)). For output row v, compute pitch = degrees(atan2(H,D) - atan2(v-cy,fy)). Use v = 704 for the nominal setting and 719 for the last-row setting. If the lens moves with pitch, update its location from the CAD transformation and solve this equation iteratively. Check the residual by projecting the rail into the final assembly. Report optical pitch and the physical bracket angle relative to its mating surface separately.

Use fy and cy from the actual 1280 × 720 undistorted CAM_A output matrix when available. For a first CAD pass ONLY, assume full horizontal coverage of 69°, square pixels, fy = 640 / tan(34.5°) ≈ 931.2 px and cy = 359.5 px. This estimates a 21.1° downward half-angle. The full sensor's 55° vertical FOV, the stereo mono lenses and our previous webcam do not specify this stream's actual lower ray. As a sanity check, E = 1.5 in, Z = 0 gives 39.4° minimum and 40.2° nominal. With the same extension and Z = -1 in, nominal becomes 38.4°. Recalculate using the final design.

Compare a short rigid front mount with an underslung rearward mount. The latter should bring the lens below the crossbar, slightly behind its front face, only if the three lenses have a clear sightline and the camera and USB plug fit. Try E = -1 in, Z = -3.5 in and 26° down as a candidate. Show the farthest visible point at rail height, floor and ball-center height, plus the visible height of a nearby opponent, for each design. If floor and bumper measurements are missing, parameterize them. Select the option preserving the most useful forward view without obscuring the front edge. As an optional comparison only, a 4:3 view retaining more sensor height could reduce the downward tilt, but the installed pipeline and calibration require 1280 × 720.

Check near focus as well as framing
Luxonis lists a 50 cm near focus distance for the fixed-focus RGB camera. Check camera-axis depth and slant distance to the front rail and to the near surface of a 150 mm ball touching the rail, including at lateral offsets. The rail itself can be soft if its position remains obvious. Estimate the closest distance where the ball should be sharp and visible in both the color and stereo images. If focus at contact is marginal, propose an alternative farther back and check the structure and USB clearance. Flag any result inside the focus limit for a physical test. Do not treat a visible rail as proof of reliable stereo depth.

Mechanical requirements and deliverables
Design a rigid, lockable pitch adjustment with at least ±5° trim around the calculated position. Consider a 20–47° range if both mounting options can use the same bracket. Put the pivot near the optical center if practical, with supported sides, positive clamping, indexed marks and accessible fasteners. Keep all three optical paths clear, the stereo baseline level, and leave clearance for USB-C insertion, bend radius, strain relief, cooling, installation tools and the robot structure throughout the sweep. Use measured or verified mounting features. Run an interference check. Show a section through the center lens with upper and lower RGB rays, the visible edge, near floor blind zone and far sightline. Verify the usable width at the front and show whether the rail corners fit. Check the stereo overlap separately. Provide editable CAD, STEP, individual printable parts if appropriate, hardware list, dimensioned drawings, actual E, Z, D, H, pitch and final robot-to-RGB pose. Call out any dimensions still needing a physical measurement.
```

## Why the pitch changes

The [fixed-focus specifications](https://docs.luxonis.com/hardware/products/oak-d-s2) give nominal fields of view of 69° horizontal and 55° vertical for the color camera. The two mono cameras are 80° horizontal and 55° vertical with a 75 mm baseline. The [camera pipeline](../custom_vision/oak.py) requests undistorted 1280 × 720 color and aligned stereo depth. The full sensor is taller relative to its width. A full-width pinhole approximation for the requested aspect ratio gives about 42.2° total vertical view. Actual undistortion and cropping can shift both boundary rays.

The far intercept is where the upper center ray meets an imaginary horizontal plane at rail height, measured **forward from the front edge**. It estimates framing only. It cannot predict detection or depth range. E is forward of the upper tube’s front face and Z is above its top. All four offsets are in inches.

| E | Z | D | H | Minimum down | Aim for row 704 | Far intercept at row 704 setting |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 0 | 10 | 15 | 35.2° | 36.0° | 1.18 m |
| 1 | 0 | 9 | 15 | 37.9° | 38.7° | 0.97 m |
| 1.5 | 0 | 8.5 | 15 | 39.4° | 40.2° | 0.89 m |
| 1.5 | −1 | 8.5 | 14 | 37.6° | 38.4° | 0.92 m |
| 2 | 0 | 8 | 15 | 40.8° | 41.6° | 0.81 m |
| 0 | −3 | 10 | 12 | 29.1° | 29.9° | 1.72 m |
| −1 | −3.5 | 11 | 11.5 | 25.2° | 26.0° | 3.15 m |

**Why consider mounting below the tube?** Moving the camera forward demands more downward pitch and can cut off the approach to distant balls or the upper part of an opponent. For the underslung example with a 2-inch-tall tube, the optical center would sit 1.5 inches below its underside. Verify clearance for the tilted housing, plug, turning cables and all three sightlines in CAD. At this distance, check actual sharpness near the rail. Luxonis places the typical [fixed-focus near limit](https://docs.luxonis.com/hardware/platform/sensors/focus-type) around 50 cm.

**Optional 4:3 experiment.** At E = 1.5 and Z = 0, a hypothetical full-width 1280 × 960 mode with the same focal length and cy = 479.5 would place the rail at row 944 at about 34.0° down. The estimated far intercept at rail height would be 3.02 m. This needs a different camera profile, a verified effective projection, RGB-depth alignment checks, detector preprocessing validation and a fresh calibration binding. The current mode stays at 1280 × 720.

## Check the assembled mount

1. Keep the robot disabled on level ground. Mark the middle and both ends of the upper leading edge with contrasting tape. Check whether any front hardware is higher than this edge. Use the [official enclosure model](https://raw.githubusercontent.com/luxonis/oak-hardware/master/DM9098_OAK-D-S2/Mechanical/README.md) to check fit before fabrication.
2. Run the [OAK projection check](OAK-D-S2.md#measure-before-using-robot-coordinates). Its `rgb_half_angles_deg.down` is the angle to the last RGB row. Subtract it from the downward sightline for the minimum pitch. For the 15-pixel margin use the exported `camera_matrix` entries `fy = K[1][1]` and `cy = K[1][2]` with the equation in the prompt.
3. On the actual live image, aim the edge at row 704 or about 98% of the image height. If the edge is cropped below the image, tilt down a little more. If too much chassis is visible, tilt up. Check left/right level, tighten, and recheck.
4. Separately check FUEL near contact, the 95 cm practice line and the far end of the intended lane. Check RGB sharpness, box clipping, depth validity and measured distance in the center and on both sides. A visible rail can hide the floor just beyond it. With rail height R above the floor, a center ray grazing the edge hits the floor about D × R / H beyond the edge. This blind zone cannot be removed by pitch alone. Recheck the mount transform and camera calibration binding before trusting robot coordinates.
