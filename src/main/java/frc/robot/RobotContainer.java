package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class RobotContainer {
  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // Nothing yet. Add trigger bindings here once you have subsystems.
  }

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}