# Main sketch call tree

Solid arrow: calls. Dashed arrow: only called when `RTP_DIAG_DEBUG` is on. Grey: defined but not called yet.

```mermaid
flowchart LR
  setup --> setupSerialMonitor
  setup --> setupArduinoDue
  setup --> setupPCA9685 --> allServosOff
  setup --> setupRobotArm
  setupRobotArm --> jointDegreesToTicks
  setupRobotArm --> calcJointStepWait
  setupRobotArm --> allServosOff
  setup --> setupCurrentSensors --> setupZeroAmpsBaseline --> readCurrentSensorRaw
  setup --> setupMPU6050

  loop --> checkInput --> serialCommandLine
  serialCommandLine --> startArmInPark --> setJoint
  serialCommandLine --> readyToQueueMove
  serialCommandLine --> parseJoint --> parseLong
  serialCommandLine --> parseTicks --> parseLong
  serialCommandLine --> setNextJoint --> jointInRange
  serialCommandLine --> publishDiagnostics
  loop --> updateArmState
  updateArmState --> poseEqual
  updateArmState --> allServosOff
  updateArmState --> checkForMoveErrors --> readCurrentSensor --> readCurrentSensorRaw
  updateArmState --> updateJointState
  updateJointState --> jointStepWaitNow
  updateJointState --> incrementStep
  updateJointState --> setJoint
  updateArmState --> handleErrors
  handleErrors --> jointTicksToDegrees
  handleErrors --> stopArm --> startAlarm
  handleErrors --> allServosOff
  loop --> updateAlarm
  loop --> publishDiagnostics
  publishDiagnostics -.-> printPose
  publishDiagnostics -.-> printMPU

  subgraph unused [Not called yet]
    stopAlarm
    degreesToTicks
    ticksToDegrees
    setupROS
  end

  classDef grey fill:#EEEEEE,stroke:#888888,color:#444444
  class stopAlarm,degreesToTicks,ticksToDegrees,setupROS grey
```

`degreesToTicks` and `ticksToDegrees` use `jointDegreesToTicks` and `jointTicksToDegrees`. `setupROS` is only called when `ROS_IO` is defined.
