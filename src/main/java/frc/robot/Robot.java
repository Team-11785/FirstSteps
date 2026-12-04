// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.net.PortForwarder;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj.Preferences;
import frc.robot.LimelightHelpers;

/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  
  private final DigitalInput m_limitSwitch;
  private final TalonFX m_motor;
  private XboxController m_controller;
  private boolean canMove = true;
  
  private static final String kLimelight = "limelight";
  private static final String kKeyPref = "areaK";
  
  private double m_k = Preferences.getDouble(kKeyPref, 10.0); // default guess
  private double m_kSum = 0;
  private int m_kCount = 0;
  
  /** Distance in meters from target area, or -1 if there is no target. */
  public double getDistance() {
    if (!LimelightHelpers.getTV(kLimelight)) {
      return -1;
    }
    double ta = LimelightHelpers.getTA(kLimelight);
    if (ta <= 0) {
      return -1;
    }
    return m_k / Math.sqrt(ta);
  }
  
  /**
   * Takes one calibration sample with the target at a known distance.
   * Call it several times at different distances; k is the running average.
   */
  public void calibrateK(double knownDistanceMeters) {
    if (!LimelightHelpers.getTV(kLimelight)) {
      return;
    }
    double ta = LimelightHelpers.getTA(kLimelight);
    if (ta <= 0) {
      return;
    }
    m_kSum += knownDistanceMeters * Math.sqrt(ta);
    m_kCount++;
    m_k = m_kSum / m_kCount;
    Preferences.setDouble(kKeyPref, m_k);
  }
  
  public void resetCalibration() {
    m_kSum = 0;
    m_kCount = 0;
  }
  
  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */
  public Robot() {
    // Instantiate our RobotContainer. This will perform all our button bindings,
    // and put our
    // autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();
    m_limitSwitch = new DigitalInput(0);
    m_motor = new TalonFX(1, "rio");
    m_controller = new XboxController(0);
    canMove = false;
    SmartDashboard.putNumber("Known Distance (m)", 1.0);

    for (int port = 5800; port <= 5809; port++) {
      PortForwarder.add(port, "169.254.241.45", port);
    }
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items
   * like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled
    // commands, running already-scheduled commands, removing finished or
    // interrupted commands,
    // and running subsystem periodic() methods. This must be called from the
    // robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
    SmartDashboard.putNumber("Motor Output", m_motor.getVelocity().getValueAsDouble());
    SmartDashboard.putBoolean("can move", canMove);

    if (m_controller.getAButtonPressed()) {
      calibrateK(SmartDashboard.getNumber("Known Distance (m)", 1.0));
    }
    if (m_controller.getBButtonPressed()) {
      resetCalibration();
    }

    SmartDashboard.putNumber("Target Distance (m)", getDistance());
    SmartDashboard.putNumber("Area K", m_k);
    SmartDashboard.putNumber("Calibration Samples", m_kCount);
    SmartDashboard.putNumber("Target Area", LimelightHelpers.getTA(kLimelight));

    if (m_controller.getXButtonPressed()) {
      canMove = !canMove;
    }

    if (!canMove) {
      m_motor.set(0);
    } else {
      m_motor.set(MathUtil.applyDeadband(m_controller.getRightY(), 0.1) / 4);
    }

    // if (!m_limitSwitch.get()) {
    // // m_motor.set(0.5); // Run the motor at 50% speed
    // } else {
    // m_motor.set(0); // Stop the motor
    // }
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
  }

  @Override
  public void disabledPeriodic() {
  }

  /**
   * This autonomous runs the autonomous command selected by your
   * {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
  }
}
