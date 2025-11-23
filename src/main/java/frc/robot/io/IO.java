package frc.robot.io;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.RobotContainer;
import frc.robot.commands.windmill.*;
import frc.robot.commands.climber.*;
import frc.robot.commands.intake.*;
import frc.robot.commands.drivetrain.*;
import frc.robot.commands.windmill.elevator.*;
import frc.robot.subsystems.Elevator.ElevatorConstants;
import frc.robot.subsystems.Intake.IntakeConstants;
import frc.robot.Constants.Windmill.WindmillState;

import frc.robot.commands.states.ToCoralDropOff;
import frc.robot.commands.states.DeAlgaeReef2;
import frc.robot.commands.states.DeAlgaeReef3;
import frc.robot.commands.states.ScoreReef;
import frc.robot.commands.states.TestHandoff;

public class IO {

        public void init(RobotContainer robotContainer) {


                /*
                 * For Demoing: Changes we need
                 * 
                 * On Driver Controller:
                 * Turn drive speed down to very slow
                 * Pick Up Coral From Floor
                 * L1 Score 
                 * Score piece
                 * 
                 * On Operator [Override] Controller:
                 * Pick Up Coral From Floor
                 * L1 Score
                 * Move to L3
                 * Move to L4
                 * Handoff Coral
                 * Score piece
                 *  
                 * 
                 */

                // Initialization
                final Trigger zeroHeadingButton = Keymap.Layout.driverStartButton;
                final Trigger zeroElevator = Keymap.Layout.operatorStartButton;

                // Driver Controller
                final Trigger driverPickUpCoral = Keymap.Layout.driverRightTriggerButton;
                final Trigger driverDumpCoral = Keymap.Layout.driverLeftTriggerButton;
                final Trigger driverScoreCoral = Keymap.Layout.driverAButton;

                // Override Controller
                final Trigger operatorPickUpCoral = Keymap.Layout.operatorRightTriggerButton;
                final Trigger operatorDumpCoral = Keymap.Layout.operatorLeftTriggerButton;
                final Trigger operatorScoreCoral = Keymap.Layout.driverAButton;

                // Operator Set Position Controls
                final Trigger coralHandOff = Keymap.Layout.operatorUpButton;
                final Trigger coralDropOff4 = Keymap.Layout.operatorYButton;
                final Trigger coralDropOff3 = Keymap.Layout.operatorXButton;
                final Trigger coralDropOff2 = Keymap.Layout.operatorBButton;

                // Set Left Joystick for manual elevator/pivot movement
                final Trigger raiseElevator = Keymap.Controllers.operatorController.axisLessThan(1, -0.25);
                final Trigger lowerElevator = Keymap.Controllers.operatorController.axisGreaterThan(1, 0.25);
                final Trigger pivotClockwise = Keymap.Controllers.operatorController.axisGreaterThan(4, 0.25);
                final Trigger pivotCounterClockwise = Keymap.Controllers.operatorController.axisLessThan(4, -0.25);

                // Initialization
                zeroElevator.onTrue(new ParallelCommandGroup(new ZeroElevator(robotContainer.elevator),
                                new InstantCommand(robotContainer.intake::zeroIntake)));

                // Reset heading of robot for field relative drive
                zeroHeadingButton.onTrue(new InstantCommand(() -> robotContainer.drivetrain.zeroHeading(),
                                robotContainer.drivetrain));

                // // Limelight Buttons

                driverPickUpCoral.onTrue(new SequentialCommandGroup(
                                new Windmill(robotContainer.elevator, robotContainer.pivot,
                                                WindmillState.Home,
                                                false),
                                new InstantCommand(() -> robotContainer.endEffector.stop()),
                                new PickupCoral(robotContainer.intake)))
                                .onFalse(new RetractIntake(robotContainer.intake));

                operatorPickUpCoral.onTrue(new SequentialCommandGroup(
                        new Windmill(robotContainer.elevator, robotContainer.pivot,
                                        WindmillState.Home,
                                        false),
                        new InstantCommand(() -> robotContainer.endEffector.stop()),
                        new PickupCoral(robotContainer.intake)))
                        .onFalse(new RetractIntake(robotContainer.intake));

                driverScoreCoral.onTrue(new ScoreReef(
                                robotContainer.elevator, robotContainer.pivot, robotContainer.endEffector,
                                robotContainer.intake))
                                .onFalse(new ConditionalCommand(
                                                new SequentialCommandGroup(new WaitCommand(.5),
                                                                new Windmill(robotContainer.elevator,
                                                                                robotContainer.pivot,
                                                                                WindmillState.CoralScoreHome, true)),
                                                new SequentialCommandGroup(new WaitCommand(.5),
                                                                new Windmill(robotContainer.elevator,
                                                                                robotContainer.pivot,
                                                                                WindmillState.CoralScoreHome, true)),
                                                robotContainer.pivot::reefMirrored).andThen(new WaitCommand(.25))
                                                .andThen(new ParallelCommandGroup(
                                                                new InstantCommand(robotContainer.endEffector::stop),
                                                                new Windmill(robotContainer.elevator,
                                                                                robotContainer.pivot,
                                                                                WindmillState.Home, false))));

                operatorScoreCoral.onTrue(new ScoreReef(
                        robotContainer.elevator, robotContainer.pivot, robotContainer.endEffector,
                        robotContainer.intake))
                        .onFalse(new ConditionalCommand(
                                        new SequentialCommandGroup(new WaitCommand(.5),
                                                        new Windmill(robotContainer.elevator,
                                                                        robotContainer.pivot,
                                                                        WindmillState.CoralScoreHome, true)),
                                        new SequentialCommandGroup(new WaitCommand(.5),
                                                        new Windmill(robotContainer.elevator,
                                                                        robotContainer.pivot,
                                                                        WindmillState.CoralScoreHome, true)),
                                        robotContainer.pivot::reefMirrored).andThen(new WaitCommand(.25))
                                        .andThen(new ParallelCommandGroup(
                                                        new InstantCommand(robotContainer.endEffector::stop),
                                                        new Windmill(robotContainer.elevator,
                                                                        robotContainer.pivot,
                                                                        WindmillState.Home, false))));
                                                        
                coralDropOff2.onTrue(new SequentialCommandGroup(
                                new ParallelCommandGroup(
                                                new InstantCommand(
                                                                () -> robotContainer.intake.setDeployRotation(
                                                                                IntakeConstants.kIntakeScoreAngle)),
                                                new Elevator(robotContainer.elevator,
                                                                ElevatorConstants.kElevatorCoralDropOff2Height)),
                                new WaitUntilCommand(() -> robotContainer.elevator
                                                .elevatorAtCoralDropOff2Height()),
                                new ToCoralDropOff(robotContainer.elevator, robotContainer.pivot,
                                                robotContainer.intake, robotContainer.endEffector,
                                                WindmillState.CoralDropOff2, true)));


                coralDropOff3.onTrue(new ToCoralDropOff(robotContainer.elevator, robotContainer.pivot,
                                robotContainer.intake, robotContainer.endEffector, WindmillState.CoralDropOff3, true));


                coralDropOff4.onTrue(new SequentialCommandGroup(
                                new Elevator(robotContainer.elevator, ElevatorConstants.kElevatorCoralDropOff4Height),
                                new WaitUntilCommand(() -> robotContainer.elevator.elevatorAtCoralDropOff4Height()),
                                new ToCoralDropOff(robotContainer.elevator, robotContainer.pivot,
                                                robotContainer.intake, robotContainer.endEffector,
                                                WindmillState.CoralDropOff4, true)));

                coralHandOff.onTrue(new TestHandoff(robotContainer.elevator, robotContainer.pivot,
                                robotContainer.intake, robotContainer.endEffector));


                pivotClockwise.onTrue(new InstantCommand(robotContainer.pivot::start, robotContainer.pivot)).onFalse(
                                new InstantCommand(robotContainer.pivot::holdPivotArmManual, robotContainer.pivot));
                pivotCounterClockwise.onTrue(new InstantCommand(robotContainer.pivot::reverse, robotContainer.pivot))
                                .onFalse(new InstantCommand(robotContainer.pivot::holdPivotArmManual,
                                                robotContainer.pivot));

                raiseElevator.whileTrue(new InstantCommand(robotContainer.elevator::moveUp, robotContainer.elevator)
                                .andThen(new WaitUntilCommand(() -> robotContainer.elevator.ElevatorRaiseLimitHit()))
                                .andThen(new InstantCommand(robotContainer.elevator::holdHeight,
                                                robotContainer.elevator)))
                                .onFalse(new InstantCommand(robotContainer.elevator::holdHeight,
                                                robotContainer.elevator));
                lowerElevator.whileTrue(new InstantCommand(robotContainer.elevator::moveDown, robotContainer.elevator))
                                .onFalse(new InstantCommand(robotContainer.elevator::holdHeight,
                                                robotContainer.elevator));
        }
}