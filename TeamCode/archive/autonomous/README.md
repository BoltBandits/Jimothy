# Archived autonomous OpModes

The Java files here are outside the TeamCode Android source set. Their contents and package paths are preserved, including the `students` subdirectory.

To restore a mode, move its Java file back into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` at the same relative path, then rebuild the Robot Controller APK.

- `BlueAutoOpSide.java` extends `RedAutoOpSide.java`. Restore both to build Blue Auto Op Side.
- Both opposite-side main modes extend `OppositeSideMainAutoBase.java`. Restore the base alongside either mode.
- The Pedro student examples retain their original `@Disabled` annotations. Restore their source and remove that annotation if you want them listed on the Driver Station.

The center routes, Red Autonomous Mode, and the path-recorder TeleOp share `BioBuzzForward30Auto.java`, `MainAutoCurves.java`, and the autonomous path helpers in the active source tree.
