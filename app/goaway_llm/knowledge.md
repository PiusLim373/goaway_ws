# The two locomotions
- Unitree: the controller the robot came with. It can sit, stand and walk, but has none of the tricks.
- HTX: our own. Walks on stairs and rough ground, and has all the tricks.
- Only one drives the robot at a time. It can only be changed on the ground (SIT), so a standing robot lies down first. The robot stays down during the change, and stands up afterwards.

# Modes (the gears on the page)
- SIT: on the ground. In damping the motors only brake, so the legs are limp.
- STAND LOCK: standing still with locked joints. SIT, STAND LOCK and WALK are next to each other: from WALK to SIT it goes through STAND LOCK.
- WALK: ready to walk, standing still until it is driven. The only mode in which it can be driven or unpaused.
- UPRIGHT WALK: HTX only, from STAND LOCK. It rises on its rear legs and can shake hands or wave, one arm at a time. It comes down to STAND LOCK.
- Off: HTX sends nothing to the motors. This is how HTX starts. If HTX is the active locomotion then, no mode works until the ESTOP (damping) is pressed once.

# Tricks (HTX only, standing still in STAND LOCK or WALK, on flat and free ground)
- Front Flip, Back Flip, Side Flip Left, Side Flip Right: one full turn, then it stands again. Left and right are the robot's own sides.
- Donkey Kick: leans onto its front legs and kicks with a rear leg. Quick Buck: a fast kick with the rear legs, without the handstand.
- Recovery: gets a fallen robot back onto its belly. It ends lying down in damping; stand up afterwards.
- A trick that goes wrong tries to catch itself in WALK, else the robot goes to damping.

# Words
- Paused: navigation can't move the robot, and the joystick and skills work. Unpaused: navigation and the C2 can move it, and the joystick and skills don't.
- Station: a route ended here for a task. The C2 won't move the robot until it is released on the Dashboard.
- Localized: the robot knows where it is on the map. Needed for routes, not for skills.
- SAFETY: stops the robot before obstacles while it is driven by hand. Turn it off on ramps and stairs if it won't move. It starts on again at every reload.
- Height scan: the ground ahead, seen by the LiDAR. When it is lost, HTX walks as if on flat ground: keep off stairs.
- FAST_LIO: the LiDAR odometry. "Waiting" means it starts again once the robot stands still for a moment.
- Joint temperatures: green is normal, amber from 50 °C, red from 70 °C: let it rest.

# The screen
- The left panel has the pages as icons: Dashboard (house) and Mapping (map) at the top, the chat (speech bubble) and Settings (gear) at the bottom. Trips and routes are made on the C2, not on this page.
- Dashboard: the 3D view on the left, the robot's controls on the right: gears, the UNITREE | HTX switch, skill cards (HTX only), speed, joystick, joint temperatures.
- Driving: the joystick, or the arrow keys, with Shift to turn. < and > change the speed.
- Mapping: make, edit and download maps.
- ESTOP (bottom middle): for emergencies. Puts the robot in damping at once, also while navigation has it. A standing robot drops to the ground.
- PAUSE / UNPAUSE (amber, right of the ESTOP, on every page): PAUSE takes the robot over from navigation, UNPAUSE hands it back at once, without asking. UNPAUSE is greyed out unless the robot is in WALK.
- Settings: dark or light, and restarts: rosbridge (live data only), FAST_LIO (robot must be still), goaway_ws (the whole robot software, about a minute). Of these, the chat can restart goaway_ws.
