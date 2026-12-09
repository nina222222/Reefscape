package frc.robot.subsystems;

import static frc.robot.Constants.kRumbleIntensity;
import static frc.robot.Constants.kRumbleTimeoutSecs;
import static frc.robot.Constants.RobotK.*;

import java.util.Optional;
import java.util.function.DoubleConsumer;

import com.ctre.phoenix6.Utils;

import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import static frc.robot.subsystems.Elevator.EleHeight.*;

import frc.robot.Robot;
import frc.robot.subsystems.Elevator.AlgaeHeight;
import frc.robot.subsystems.Elevator.EleHeight;
import frc.robot.vision.Vision;
import frc.util.WaltLogger;
import frc.util.WaltLogger.BooleanLogger;
import frc.util.WaltLogger.DoubleLogger;
import frc.util.WaltLogger.IntLogger;
import frc.util.WaltLogger.StringLogger;

public class Superstructure {
    private final Coral m_coral;
    private final Finger m_finger;
    private final Elevator m_ele;
    private final Optional<Vision> m_cam1; // creating final variables for the coral, finger, elevator and the camera the vision one

    public final EventLoop stateEventLoop = new EventLoop();//loop of constant things to happen
    private State m_state = State.IDLE;//starting at neutral

    private final Trigger trg_isSimulation = new Trigger(Robot::isSimulation);//trigger to see if the robot is in simulation rn

    /* requests */
    /* reqs: auton */
    private boolean m_autonEleToHPReq = false;//creatting boolean variables for each auton for ele to hr through l4 requests, all set to false
    private boolean m_autonEleToL1Req = false;
    private boolean m_autonEleToL2Req = false;
    private boolean m_autonEleToL3Req = false;
    private boolean m_autonEleToL4Req = false;
    private boolean m_autonScoreReq = false; //creating an auton score request

    private boolean m_simIntook = false;
    private boolean m_simScored = false;//all simulations to false

    /* state transitions */
    /* autoTrgs */
    private final Trigger trg_autonEleToHPReq = new Trigger(() -> m_autonEleToHPReq);
    private final Trigger trg_autonL1Req = new Trigger(() -> m_autonEleToL1Req); 
    private final Trigger trg_autonL2Req = new Trigger(() -> m_autonEleToL2Req); 
    private final Trigger trg_autonL3Req = new Trigger(() -> m_autonEleToL3Req); 
    private final Trigger trg_autonL4Req = new Trigger(() -> m_autonEleToL4Req); 
    private final Trigger trg_autonScoreReq = new Trigger(() -> m_autonScoreReq);//triggers for auton to ele to hr-l4 req and score to the booleans we made earlier with ->

    /* teleopTrgs */
    private final Trigger trg_teleopEleToHPReq;
    private final Trigger trg_teleopL1Req; 
    private final Trigger trg_teleopL2Req; 
    private final Trigger trg_teleopL3Req; 
    private final Trigger trg_teleopL4Req; 
    private final Trigger trg_teleopScoreReq;
    private final Trigger trg_algaeRemovalL2Req;
    private final Trigger trg_algaeRemovalL3Req;//creating the final variables in a trigger for teleop from HR-L4 plus score and algae removal 2 and 3 request

    /* teleopTrgs: overrides */
    private final Trigger trg_inOverride;//creating a variable for the in override as a trigger
    /* sim transitions */
    private final Trigger simTransTrg_intook = new Trigger(() -> m_simIntook);
    private final Trigger simTransTrg_scored = new Trigger(() -> m_simScored);// trigger variables for the transtrig intook and scored calling on boolean variables for sim intook and scored
    /* Frsies Transition Trigs */
   private final Trigger transTrg_eleNearSetpt; // trigger made for the ele near set pt, for the top sensor and for the bottom sensor
    private final Trigger transTrg_topSensor;
    private final Trigger transTrg_botSensor;//creating the triggers for the transitions for top and bottom sensor

    /* states */
    public final Trigger stateTrg_idle = new Trigger(stateEventLoop, () -> m_state == State.IDLE);
    public final Trigger stateTrg_eleToHP = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_HP);
    public final Trigger stateTrg_intaking = new Trigger(stateEventLoop, () -> m_state == State.INTAKING);
    public final Trigger stateTrg_slowIntake = new Trigger(stateEventLoop, () -> m_state == State.SLOW_INTAKE);
    public final Trigger stateTrg_intook = new Trigger(stateEventLoop, () -> m_state == State.INTOOK);
    public final Trigger stateTrg_eleToL1 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L1);
    public final Trigger stateTrg_eleToL2 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L2);
    public final Trigger stateTrg_eleToL3 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L3);
    public final Trigger stateTrg_eleToL4 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L4);
    public final Trigger stateTrg_scoreReady = new Trigger(stateEventLoop, () -> m_state == State.SCORE_READY);
    public final Trigger stateTrg_scoring = new Trigger(stateEventLoop, () -> m_state == State.SCORING);
    public final Trigger stateTrg_scored = new Trigger(stateEventLoop, () -> m_state == State.SCORED);//triggers for idle, ele to hp, intake, slow intake, intook eleto1-4, score ready, scoring, and scored all set to their enums equaling m_state all at our even loop

    public final Trigger stateTrg_algaeRemovalL2 = new Trigger(stateEventLoop, () -> m_state == State.ALGAE_FINGER_L2);
    public final Trigger stateTrg_algaeRemovalL3 = new Trigger(stateEventLoop, () -> m_state == State.ALGAE_FINGER_L3);//creating triggers for the state of the algae removal at l2 and l3 in the event loop, all setting the state to the enums at finger l2 and l3

    public final Trigger stateTrg_eleToClimb = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_CLIMB);
    public final Trigger stateTrg_climbReady = new Trigger(stateEventLoop, () -> m_state == State.CLIMB_READY);
    public final Trigger stateTrg_climbing = new Trigger(stateEventLoop, () -> m_state == State.CLIMBING);
    public final Trigger stateTrg_climbed = new Trigger(stateEventLoop, () -> m_state == State.CLIMBED);//we are creating new triggers for ele to climb, climb redy ing and ed, all in the event loop with -> that are state to their enums

    /* sm odds & ends */
    private final DoubleConsumer m_driverRumbler;// a consumer takes in smth, updates itself constantly taking in a double as the data type object, now going into a driver rumble
    private final Trigger trg_hasCoral;//we are creating triggers that dont have anything on them, just for the has coral

    /* loggin' */
    private DoubleLogger log_stateIdx = WaltLogger.logDouble(kLogTab, "state idx");
    private StringLogger log_stateName = WaltLogger.logString(kLogTab, "state name");//logging all the numbers
    
    /* logs: state trans */
    private BooleanLogger log_autonToHPReq = WaltLogger.logBoolean(kLogTab, "AUTON to HP req");
    private BooleanLogger log_autonScoreReq = WaltLogger.logBoolean(kLogTab, "AUTON score req");

    private BooleanLogger log_teleopToHPReq = WaltLogger.logBoolean(kLogTab, "TELEOP to HP req");
    private BooleanLogger log_teleopScoreReq = WaltLogger.logBoolean(kLogTab, "TELEOP score req");
   
    private BooleanLogger log_eleAtSetpt = WaltLogger.logBoolean(kLogTab, "ele at setpoint");
    private BooleanLogger log_topSensor = WaltLogger.logBoolean(kLogTab, "top beam break");
    private BooleanLogger log_botSensor = WaltLogger.logBoolean(kLogTab, "bot beam break");
    private BooleanLogger log_eleToL1Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 1 req");
    private BooleanLogger log_eleToL2Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 2 req");
    private BooleanLogger log_eleToL3Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 3 req");
    private BooleanLogger log_eleToL4Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 4 req");
    private BooleanLogger log_algaeRemovalButton = WaltLogger.logBoolean(kLogTab, "algae removal button");
    private BooleanLogger log_scoringReq = WaltLogger.logBoolean(kLogTab, "score req");

    private BooleanLogger log_hasCoral = WaltLogger.logBoolean(kLogTab, "has coral");
    /* sim stuff */
    private BooleanLogger log_simIntook = WaltLogger.logBoolean(kLogTab, "SIM intook");
    private BooleanLogger log_simScored = WaltLogger.logBoolean(kLogTab, "SIM scored");

    /* logs: pieces */
    private IntLogger log_coralScored = WaltLogger.logInt(kLogTab, "coral scored");
    private int coralScored = 0;//how much coral scored

    public Superstructure(
        Coral coral,
        Finger finger,
        Elevator ele,
        Optional<Vision> cam1,
        Trigger eleToHPReq,
        Trigger L1Req,
        Trigger L2Req,
        Trigger L3Req,
        Trigger L4Req,
        Trigger scoreReq,
        Trigger algaeRemovalL2Req,
        Trigger algaeRemovalL3Req,
        Trigger inOverride,
        Trigger simTopBeamBreak,
        Trigger simBotBeamBreak,
        DoubleConsumer driverRumbler // constructor is the parameter for coral, finger, ele, cam 1, ele to hr req, l1-l4 req, score rew, algae removal l2 and l3 req, in override, and top and bot beam break, and driver rubler
    ) {
        m_coral = coral;
        m_finger = finger;
        m_ele = ele;
        m_cam1 = cam1;//constructor for coral finger ele and cam 1
        
        /* state change trigs */
        transTrg_eleNearSetpt = new Trigger(() -> m_ele.nearSetpoint());//the transition trigger for if ele is near the set point, then new trigger that -> in elevator for near set point
        if (!Robot.isSimulation()) {
            transTrg_topSensor = m_coral.trg_topBeamBreak;
            transTrg_botSensor = m_coral.trg_botBeamBreak;//if robot isnt in simulation, then set the transition state for bot and top sensor to coral top beam break
        } else {
            transTrg_topSensor = simTopBeamBreak;//otherwise, set the trasition trigger top and bottom sensor for the sim beam break
            transTrg_botSensor = simBotBeamBreak;
        }

        /* teleop trigs */
        trg_teleopEleToHPReq = eleToHPReq;
        trg_teleopL1Req = L1Req;
        trg_teleopL2Req = L2Req;
        trg_teleopL3Req = L3Req;
        trg_teleopL4Req = L4Req;
        trg_teleopScoreReq = scoreReq;
        trg_algaeRemovalL2Req = algaeRemovalL2Req;
        trg_algaeRemovalL3Req = algaeRemovalL3Req;//setting the trg teleope ele to hr - l4 req to their constructors, along with teleop score req and algae removal l2-l3 req
        /* overrides */
        trg_hasCoral = transTrg_botSensor.or(transTrg_topSensor);
        trg_inOverride = inOverride;//we do the set for the trigger has coral and in override but override is normal while has coral is fancy, setting the transition trigger bot sensor or the top sensor

        /* binded things */
        m_driverRumbler = driverRumbler;//constructor for driver rumbler

        configureStateTransitions();
        configureSimTransitions();
        configureStateActions();//now we are configureStateTransitions and sim transition and state actions
    }

    private Command takeCam1Snapshots() {
        return Commands.runOnce(() -> {
            if (m_cam1.isPresent()) {
                m_cam1.get().takeBothSnapshots();
            }
        });
    }//doing a command for taking cameria one snap shot, returing a run once cammer for if the cam 1 is present, then cam1 get and take both snapshots
    
    private void configureStateTransitions() {

        (stateTrg_idle.and(trg_teleopEleToHPReq).and(trg_inOverride.negate()).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_HP));//the trigger is  in idle and in teleop the ele is at a hr req and they have negatted the in override trigger and the robot mode triggers in telop and if it is true then we will change the state cmd to the enum ele in hr
        (stateTrg_eleToHP.debounce(0.04).and(trg_inOverride.negate()).and(transTrg_eleNearSetpt))
            .onTrue(changeStateCmd(State.INTAKING));//ele to home point that debounces at 0,04 seconds and the negates the in override and the transition trigger ele is near the set point and if true then change the state cmd to the enum intakin
        (stateTrg_intaking.and(trg_inOverride.negate()).and(transTrg_topSensor))
            .onTrue(changeStateCmd(State.SLOW_INTAKE));//we are doing a state trigger on intaking and it is negating the in override and the transition trigger is in the top sensor and if true then change the state cmd to slow intake
        (stateTrg_intaking.and(trg_inOverride.negate()).and(transTrg_botSensor))
            .onTrue(changeStateCmd(State.INTOOK));//if the state is intaking and the nergating the in override and the transition trigger is at the bottom sensor and if true, changing the state cmd to intook
        (stateTrg_slowIntake.and(trg_inOverride.negate()).and(transTrg_botSensor))
            .onTrue(changeStateCmd(State.INTOOK));//for the state trigger for slow intake and the negated the in override and the transition for the trigger bottom sensor is true then if that all is true change the state cmd to intook
        (trg_hasCoral.and(trg_inOverride.negate()).and(trg_teleopL1Req).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_L1));//if the trigger has coral and it negates the override in trigger and there is a teleop L1 req and the robot mode triggers in teleop then if that all is true, change the cmd to the enum elevelator to L1
        ((trg_hasCoral).and(trg_inOverride.negate()).and(trg_teleopL2Req).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_L2));//if the trigger has coral and the negates the in override for trigger and there is a trg telelopL2 rew and the robot mode triggers teleop, then change the state cmd to ele level 2
        ((trg_hasCoral).and(trg_inOverride.negate()).and(trg_teleopL3Req).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_L3));//if the trigger has coral and the negates the in override for trigger and there is a trg telelopL3 rew and the robot mode triggers teleop, then change the state cmd to ele level 3
        (trg_hasCoral.and(trg_inOverride.negate()).and(trg_teleopL4Req).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_L4));//if the trigger has coral and the negates the in override for trigger and there is a trg telelopL4 rew and the robot mode triggers teleop, then change the state cmd to ele level 4


        /* TODO: make debouncer time faster */
        (stateTrg_eleToL1.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))
            .onTrue(changeStateCmd(State.SCORE_READY)); //trigger in ele to L1 negated in override debounce after/for idk 0.5 and trg for ele nearstpt is true than chnage state to score ready
        (stateTrg_eleToL2.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))
            .onTrue(changeStateCmd(State.SCORE_READY)); //trigger in ele to L2 negated in override debounce after/for idk 0.5 and trg for ele nearstpt is true than chnage state to score ready
        (stateTrg_eleToL3.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))
            .onTrue(changeStateCmd(State.SCORE_READY)); //trigger in ele to L3 negated in override debounce after/for idk 0.5 and trg for ele nearstpt is true than chnage state to score ready
        (stateTrg_eleToL4.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))
            .onTrue(changeStateCmd(State.SCORE_READY)); //trigger in ele to L4 negated in override debounce after/for idk 0.5 and trg for ele nearstpt is true than chnage state to score ready
        (stateTrg_scoreReady.and(trg_inOverride.negate()).and(trg_teleopScoreReq).and(RobotModeTriggers.teleop())) 
            .onTrue(changeStateCmd(State.SCORING));//Trigger is for score ready. negate in override and if trigger teleopSCoreReq and robotmode triggers(teleop) than if all true change state command to scoring
        (stateTrg_scoring.and(trg_inOverride.negate()).and(transTrg_botSensor.negate())) 
            .onTrue(changeStateCmd(State.SCORED));//Trigger for scorng to scored state. Thsi is activated when inOverride is negated and transTRg_botSensor is negate than when its true change the state to Scored
        (stateTrg_scored.and(trg_inOverride.negate()).debounce(0.2))
            .onTrue(changeStateCmd(State.ELE_TO_HP));//Trigger for scored to ELE_TO_HP. Thsi occurs when inOverrride is negated and there is a debouce for 0.2 seconds. when it is true change the state command to ele to hp :)))).
        
         (trg_hasCoral.negate().and(trg_algaeRemovalL2Req)).and(RobotModeTriggers.teleop())
            .onTrue(changeStateCmd(State.ALGAE_FINGER_L2));//trigger hasCoral is negated and trigger trg_algaeRemovalL2Req and RobotModeTriggers.teleop is true than change the command state to to algae_finger_L2
        (trg_hasCoral.negate().and(trg_algaeRemovalL3Req)).and(RobotModeTriggers.teleop())
            .onTrue(changeStateCmd(State.ALGAE_FINGER_L3));//trigger hasCoral is negated and trigger trg_algaeRemovalL3Req and RobotModeTriggers.teleop is true than change the command state to to algae_finger_L3
        (stateTrg_algaeRemovalL2.and(trg_algaeRemovalL2Req.negate()).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_HP));//Trigger alagea romovalL2 and algaeromavelL2req. negate and ronotmodetrigger. If those are all true than chage the state command to ele to hp
        (stateTrg_algaeRemovalL3.and(trg_algaeRemovalL3Req.negate()).and(RobotModeTriggers.teleop()))
            .onTrue(changeStateCmd(State.ELE_TO_HP));//Trigger alagea romovalL3 and algaeromavelL3req. negate and ronotmodetrigger. If those are all true than chage the state command to ele to hp 

        (stateTrg_idle.and(trg_autonEleToHPReq).and(RobotModeTriggers.autonomous()))
            .onTrue(changeStateCmd(State.ELE_TO_HP));//now if the trigger is in idle, and the trigger auton has a auton to ele to hr req and the robot moter triggers at autonomous then if that all is true, change the cmd to the num ele to hp
        (trg_hasCoral.and(trg_autonL1Req).and(RobotModeTriggers.autonomous()))
            .onTrue(changeStateCmd(State.ELE_TO_L1));//now if the trigger has coral and there is auton1req and the robot mode triggers is at autonomous and if that all is true then set the ele to L1 enum
        (trg_hasCoral.and(trg_autonL2Req).and(RobotModeTriggers.autonomous()))
            .onTrue(changeStateCmd(State.ELE_TO_L2));//now if the trigger has coral and there is auton1req and the robot mode triggers is at autonomous and if that all is true then set the ele to L2 enum
        (trg_hasCoral.and(trg_autonL3Req).and(RobotModeTriggers.autonomous()))
            .onTrue(changeStateCmd(State.ELE_TO_L3));//now if the trigger has coral and there is auton1req and the robot mode triggers is at autonomous and if that all is true then set the ele to L3 enum
        (trg_hasCoral.and(trg_autonL4Req).and(RobotModeTriggers.autonomous()))
            .onTrue(changeStateCmd(State.ELE_TO_L4));//now if the trigger has coral and there is auton1req and the robot mode triggers is at autonomous and if that all is true then set the ele to L4 enum
        (stateTrg_scoreReady.and(trg_autonScoreReq).and(RobotModeTriggers.autonomous())) 
            .onTrue(changeStateCmd(State.SCORING));//now if the score is ready and the trigger auton score request and the robot mode triggers autonomous, then set the state to the SCORING enum
    }

    // cuz i dont have a joystick myself and ill usually use sim at home, im going to automate everything
    // stuff will prolly get added as i need them
    private void configureSimTransitions() {//creating a void method for configuring the simulation transition
        // (stateTrg_idle.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(1) 
        //     .onTrue(
        //         Commands.runOnce(() -> m_eleToHPStateTransReq = true)
        //     );
        (stateTrg_intaking.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5)
            .onTrue(simIntook());//now we are creating if the state trigger is intaking and -> the utils is simmulation and the robot mode triggers is at teleop and it debounces for 0.5 seconds and if all true, sim intook
        // (stateTrg_intook.and(() -> Utils.isSimulation())).debounce(1)
        //     .onTrue(
        //         Commands.sequence(
        //             Commands.runOnce(() -> m_eleToL4Req = true)
        //         )
        //     );
        (stateTrg_scoreReady.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5)
            .onTrue(simScored());//if score ready and -> utils is simulation and the robot mode is at teleop and debounce is 0,5 second, then if all true go to sim scored
        // (stateTrg_scoring.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5)
        //     .onTrue(simScored());

        simTransTrg_intook//of the sim transition trigger is in intook, and if true then do the command sequence of changing the state cmd to intook enum and run ounce -> simintook to false
            .onTrue(
                Commands.sequence(
                    changeStateCmd(State.INTOOK),
                    Commands.runOnce(() -> m_simIntook = false)
                )
            );

        simTransTrg_scored//if the simulation trans trg score, then if true do the command sequence of changing the state cmd to scoring and wait 5 seconds and then change the state to scored enum and run once the sim scored false
            .onTrue(
                Commands.sequence(
                    changeStateCmd(State.SCORING),
                    Commands.waitSeconds(.5),
                    changeStateCmd(State.SCORED),
                    Commands.runOnce(() -> m_simScored = false)
                ));
    }

    private void configureStateActions() {//now we are creating a method of configure state actions 
        stateTrg_idle//if the state is idle, then reset everything
            .onTrue(resetEverything());

        stateTrg_eleToHP//if the state trig ele is at home point, then set the commands parallel of m_ele.toHeightCoral -> home point then run the command once of -> of the auton request elevator to homepoint as false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> HP),
                    Commands.runOnce(() -> m_autonEleToHPReq = false)
                )
            );

        stateTrg_intaking//if the state is intaking, then do a command sequence of the m_coral fast intake and wait until the  the trigger top beam break and print out "RUMBLE coming to a controller near you soon..."
            .onTrue(
                Commands.sequence(
                    m_coral.fastIntake(),
                    Commands.waitUntil(m_coral.trg_topBeamBreak),
                    Commands.print("RUMBLE coming to a controller near you soon...")
                    // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
                )
            );

        stateTrg_slowIntake//for if the state of the trigger slow intake and if true, then do these in a sequence of commands deadline then commands wait until the trigger bottom beam break then do the commands repeating sequence then do the coral slow intake wait 1 second and then do an slow intake reversal and wait 0.05 seconds
            .onTrue(
                Commands.sequence(
                    Commands.deadline(Commands.waitUntil(m_coral.trg_botBeamBreak),
                        Commands.repeatingSequence(
                            m_coral.slowIntake(),
                            Commands.waitSeconds(1),
                            m_coral.slowIntakeReversal(),
                            Commands.waitSeconds(0.05)
                        )
                    )
                ).alongWith(takeCam1Snapshots())//and with the same line at the end of until on true, then along with take cam1 snap shots
            );
        
        stateTrg_intook//now if the state trigger is intook, then on true set the m-coral to the stop coral motor cmd along with the command to print the "in intook the state"
            .onTrue(m_coral.stopCoralMotorCmd().alongWith(Commands.print("in intook the state")));
        
        stateTrg_eleToL1//now if the state is at ele of level 1 on if true, then set the commands parallel to even of height correct -> level 1 and the command run once -> auton ele to level 1 request is false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L1),
                    Commands.runOnce(() -> m_autonEleToL1Req = false)
                )
            );

        stateTrg_eleToL2//now if the state is at ele of level 2 on if true, then set the commands parallel to even of height correct -> level 2 and the command run once -> auton ele to level 2 request is false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L2), 
                    Commands.runOnce(() -> m_autonEleToL2Req = false)
                )
            );

        stateTrg_eleToL3//now if the state is at ele of level 3 on if true, then set the commands parallel to even of height correct -> level 3 and the command run once -> auton ele to level 3 request is false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L3),
                    Commands.runOnce(() -> m_autonEleToL3Req = false)
                )
            );

        stateTrg_eleToL4//now if the state is at ele of level 4 on if true, then set the commands parallel to even of height correct -> level 4 and the command run once -> auton ele to level 4 request is false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L4),
                    Commands.runOnce(() -> m_autonEleToL4Req = false)
                )
            );

        stateTrg_scoreReady//now if it is score ready is true, then print out """RUMBLE coming to a controller near you soon..." along with the cam 1 snap shots
            .onTrue(
                Commands.print("RUMBLE coming to a controller near you soon...").alongWith(takeCam1Snapshots())
                // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
            );

        stateTrg_scoring//now if the state trgs is scoring in the command sequence and if the m coral is at score then command wait until m coral tri bottom beam break negate and m coral stop coral motor cmd and them print"in scoring the state" and outside of that but in the on true along with cam 1 snap shots
            .onTrue(
                Commands.sequence(
                    m_coral.score(),
                    Commands.waitUntil(m_coral.trg_botBeamBreak.negate()),
                    m_coral.stopCoralMotorCmd(),
                    Commands.print("in scoring the state")
                ).alongWith(takeCam1Snapshots())
            );

        // CURRENTLY UNUSED
        // stateTrg_scored
        //     .onTrue(
        //         Commands.sequence(
        //             Commands.waitSeconds(0.2),
        //             Commands.print("RUMBLE coming to a controller near you soon...")
        //         )
        //         // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
        //     );

        stateTrg_algaeRemovalL2//now state the trg for the algae removal Level 2 and on true then the command parallel then m ele to heigh algae -> to the algae height .L2 and then algae removal
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightAlgae(() -> AlgaeHeight.L2),
                    algaeRemoval()
                )
            );

        stateTrg_algaeRemovalL3//now state the trg for the algae removal Level 3 and on true then the command parallel then m ele to heigh algae -> to the algae height .L3 and then algae removal
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightAlgae(() -> AlgaeHeight.L3),
                    algaeRemoval()
                )
            );

        // stateTrg_eleToClimb
        //     .onTrue();

        // stateTrg_climbReady
        //     .onTrue(null);

        // stateTrg_climbing
        //     .onTrue(null);

        // stateTrg_climbed
        //     .onTrue(null);
    }

    /* state change methods */
    private Command changeStateCmd(State newState) {//the command of the change state cmd with the parameter of new state and we are returning the command run once continued
        return Commands.runOnce(() -> {
            if (newState == m_state) {//if the new state equals the m_state then return ; and after sout "[SUPER] Changing state from (" + m_state.name + ") to (" + newState.name + ")" and continued
                return;
            }
            System.out.println("[SUPER] Changing state from (" + m_state.name + ") to (" + newState.name + ")");
            m_state = newState;//set mstate to new state a
            log_stateIdx.accept(m_state.idx);//LOGS ?????????????????????????
            log_stateName.accept(m_state.name);
            if (newState == State.SCORED) {//and if the the new state equals the enum scored then add one to coral scored
                coralScored++;
                log_coralScored.accept(coralScored);//LOGS???????????????????????
            }
        });
    }

    public Command forceIdle() {//now we are doing the command force idle and return the new stat cmd to idle
        return (changeStateCmd(State.IDLE));
    }

    public Command forcetoHP() {//now do the force command to home point and return the enum of state cmd and the ele to home point
        return (changeStateCmd(State.ELE_TO_HP));
    }
    public Command forceStateToIntake() {//now do the force command of the state to intake and return the state cmd of the enum intaking
        return (changeStateCmd(State.INTAKING));
    }
   public Command forceShoot() {//now do the force command shoot and return the m_coral and score
        return m_coral.score();
    }
    public Command changeStateToScored() {//now we do a command of change state to scored and return the state cmd of the scored
        return (changeStateCmd(State.SCORED));
    }
    public Command forceL1() {//now we are doing the force command for level 1 and return the state cmd of the enum of the elevator to level 1
        return (changeStateCmd(State.ELE_TO_L1));
    }
    public Command forceL2() {//now we are doing the force command for level 2 and return the state cmd of the enum of the elevator to level 2
        return (changeStateCmd(State.ELE_TO_L2));
    }
    public Command forceL3() {//now we are doing the force command for level 3 and return the state cmd of the enum of the elevator to level 3
        return (changeStateCmd(State.ELE_TO_L3));
    }
    public Command forceL4() {//now we are doing the force command for level 4 and return the state cmd of the enum of the elevator to level 4
        return (changeStateCmd(State.ELE_TO_L4));
    }

    /* methods that Actually Do Things */
    public Command resetEverything() {
        return Commands.sequence(
            m_coral.stopCoralMotorCmd(),
            Commands.print("in reset everything"),
            m_ele.toHeightCoral(() -> HOME),
            driverRumble(0, kRumbleTimeoutSecs)
        );
    }

    public Command algaeRemoval() {
        return baseAlgaeRemoval();
    }

    public Command baseAlgaeRemoval() {
        return Commands.startEnd(
            () -> {
                m_finger.fingerOut();
                m_coral.runWheelsAlgaeRemoval();
            }, () -> {
                m_finger.fingerIn();
                m_coral.stopCoralMotor();
            }
        );
    }

    public Trigger getBottomBeamBreak() {
        return m_coral.trg_botBeamBreak;
    }

    public Trigger getTopBeamBreak() {
        return m_coral.trg_topBeamBreak;
    }

    /* to be used in auton */
    public Command autonEleToHPReq() {
        return Commands.runOnce(() -> m_autonEleToHPReq = true);
    }

    public Command autonEleToL1Req() {
        return Commands.runOnce(() -> m_autonEleToL1Req = true);
    }

    public Command autonEleToL2Req() {
        return Commands.runOnce(() -> m_autonEleToL2Req = true);
    }

    public Command autonEleToL3Req() {
        return Commands.runOnce(() -> m_autonEleToL3Req = true);
    }

    public Command autonEleToL4Req() {
        return Commands.runOnce(() -> m_autonEleToL4Req = true);
    }

    // use this in autonfactory
    public Command autonEleToScoringPosReq(EleHeight height) {
        if(height == L1) {
            return autonEleToL1Req();
        } else if(height == L2) {
            return autonEleToL2Req();
        } else if(height == L3) {
            return autonEleToL3Req();
        } else if(height == L4) {
            return autonEleToL4Req();
        } else {
            return Commands.print("invalid height for auton score req. wanted " + height);
        }
    }

    public Command autonPreloadReq() {
        return (changeStateCmd(State.INTOOK));
    }

    public Command autonScoreReq() {
        return Commands.sequence(
            Commands.print("score"),
            Commands.runOnce(() -> m_autonScoreReq = true)
        );
    }

    /* to be used in sim */
    public Command simIntook() {
        return Commands.runOnce(() -> m_simIntook = true);
    }

    public Command simScored() {
        return Commands.runOnce(() -> m_simScored = true);
    }

    /* rumblin' */
    private Command driverRumble(double intensity, double secs) {
        return Commands.startEnd(
           () -> m_driverRumbler.accept(intensity),
           () -> m_driverRumbler.accept(0)
        ).withTimeout(secs);
    }

    /* loggin' */
   public void logState() {
        log_stateIdx.accept(m_state.idx);
        log_stateName.accept(m_state.name);
    }

    public void logRequests() {
        log_autonToHPReq.accept(trg_autonEleToHPReq);
        log_autonScoreReq.accept(trg_autonScoreReq);

        log_teleopToHPReq.accept(trg_teleopEleToHPReq);
        log_teleopScoreReq.accept(trg_teleopScoreReq);

        log_eleToL1Req.accept(trg_teleopL1Req);
        log_eleToL2Req.accept(trg_teleopL2Req);
        log_eleToL3Req.accept(trg_teleopL3Req);
        log_eleToL4Req.accept(trg_teleopL4Req);

        log_algaeRemovalButton.accept(trg_algaeRemovalL2Req.or(trg_algaeRemovalL3Req));
    }

    public void logStateChangeReqs() {
        // TODO: readd logging back in

        log_eleAtSetpt.accept(transTrg_eleNearSetpt);
        log_topSensor.accept(transTrg_topSensor);
        log_botSensor.accept(transTrg_botSensor);

        log_hasCoral.accept(trg_hasCoral);
        log_scoringReq.accept(trg_teleopScoreReq.or(trg_autonScoreReq));
    }

    public void logSimThings() {
        log_simIntook.accept(m_simIntook);
        log_simScored.accept(m_simScored);
    }

    public void periodic() {
        stateEventLoop.poll();
        logRequests();
        logStateChangeReqs();
        logState();

        if(Robot.isSimulation()) {
            logSimThings();
        }
    }

    public enum State {
        IDLE(0, "idle"),
        ELE_TO_HP(1, "ele to intake"),
        INTAKING(2, "intaking"),
        SLOW_INTAKE(3, "slow intake"),
        INTOOK(4, "intook"),
        ELE_TO_L1(5.1, "ele to L1"),
        ELE_TO_L2(5.2, "ele to L2"),
        ELE_TO_L3(5.3, "ele to L3"),
        ELE_TO_L4(5.4, "ele to L4"),
        SCORE_READY(6, "score ready"),
        SCORING(7, "scoring"),
        SCORED(8, "scored"),
        
        ALGAE_FINGER_L2(9.2, "algae finger"),
        ALGAE_FINGER_L3(9.3, "algae finger"),

        ELE_TO_CLIMB(10, "ele to climb"),
        CLIMB_READY(11, "climb ready"),
        CLIMBING(12, "climbing"),
        CLIMBED(13, "climbed");

        public final double idx;
        public final String name;
  
        private State(double index, String _name) {
            idx = index;
            name = _name;
        }
    }
}
