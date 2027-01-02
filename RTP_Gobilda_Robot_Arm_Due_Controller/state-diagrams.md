# State diagrams

Solid arrow: in the sketch. Dashed arrow or dashed box: designed, not in the sketch yet.

## Arm states (`armState`)

```mermaid
flowchart TD
  Setup([Setup])
  Parked["<b>arm_Parked</b><br/>servo outputs off"]
  Idle["<b>arm_Idle</b><br/>holding a pose, or between<br/>two waypoints of a trajectory"]
  Moving["<b>arm_Moving</b><br/>stepping to a pose"]
  Error["<b>arm_Error</b>"]

  Setup -->|park sensor on| Parked
  Setup -->|"PCA9685 not found,<br/>park sensor off,<br/>current sensors not calibrated<br/>or MPU6050 not found"| Error
  Parked -->|"start command, park sensor on:<br/>servos on at park pose"| Idle
  Idle -->|next pose or waypoint| Moving
  Moving -->|pose reached| Idle
  Idle -->|"park pose, park sensor on,<br/>no trajectory: servos off"| Parked
  Idle -->|park pose, park sensor off| Error
  Idle -->|current overload| Error
  Idle -->|"start trajectory at parkStep2,<br/>park sensor still on"| Error
  Moving -->|current overload| Error
  Error -->|manual intervention and reboot| Setup
  Moving -.->|"park sensor on before last<br/>parking move, or loss of<br/>position integrity"| Error
  Idle -.->|loss of position integrity| Error
  Error -.->|error recovery| Parked

  classDef err fill:#FCE0D4,stroke:#B5532A,color:#5A2410
  class Error err
```

## Joint states (`jointState`)

```mermaid
flowchart LR
  JIdle["<b>joint_Idle</b><br/>holding a position"]
  JMoving["<b>joint_Moving</b><br/>stepping to a position"]
  JError["<b>joint_Error</b><br/>triggers arm_Error,<br/>resolved at arm level"]

  JIdle -->|next position| JMoving
  JMoving -->|position reached| JIdle
  JIdle -->|current overload| JError
  JMoving -->|current overload| JError

  classDef err fill:#FCE0D4,stroke:#B5532A,color:#5A2410
  class JError err
```

## Error handling (`armError`, in `handleErrors()`)

```mermaid
flowchart LR
  OK[OK state]
  Overload(["joint_error_CurrentOverload<br/>report joint, angle and amps"])
  Unpark([arm_error_UnparkingFail])
  Unknown([arm_error_UnknownPosition])
  NoSensor([arm_error_ParkPoseButNoSensor])
  NotParked([arm_error_NotParkedAtSetup])
  PCA([arm_error_PCA9685notFound])
  ACS([arm_error_calibrateACS712whenNotParked])
  MPU([arm_error_MPU6050notFound])
  Return(["back off joint,<br/>then returnToPark"])
  Stop(["<b>stopArm</b><br/>clear queues and trajectory,<br/>sound alarm"])
  Off(["<b>Off</b><br/>servos off, no further movement.<br/>Check, park by hand, reboot"])

  OK --> Overload --> Stop
  OK --> Unpark --> Stop
  OK -.-> Unknown --> Stop
  OK --> NoSensor --> Off
  OK --> NotParked --> Off
  OK --> PCA --> Off
  OK --> ACS --> Off
  OK --> MPU --> Off
  Stop --> Off
  Overload -.-> Return
  Return -.->|park pose not achieved| Stop
  Return -.->|park pose and park sensor on| OK

  classDef err fill:#FCE0D4,stroke:#B5532A,color:#5A2410
  classDef todo fill:#FFFFFF,stroke:#888888,color:#444444,stroke-dasharray: 5 5
  class Overload,Unpark,NoSensor,NotParked,PCA,ACS,MPU,Stop,Off err
  class Unknown,Return todo
```
