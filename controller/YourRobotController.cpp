#include <cnoid/RangeCamera>
#include <cnoid/RangeSensor>
#include <cnoid/SharedJoystick>
#include <cnoid/SimpleController>
#include <cnoid/SpotLight>
#include <algorithm>
#include <string>

using namespace std;
using namespace cnoid;

class YourRobotController : public SimpleController
{
    bool useWheel;
    int spacerActuationMode;
    int numTrackPairs;
    Link* trackL[3];
    Link* trackR[3];
    Link* spacerJoint[4];
    double dt;

    struct DeviceInfo {
        Device* device;
        int buttonId;
        bool prevButtonState;
    };
    DeviceInfo devices[3];
    SpotLight* light;

    SharedJoystickPtr joystick;
    int targetMode;

public:
    virtual bool initialize(SimpleControllerIO* io) override;
    virtual bool control() override;

private:
    void controlTracks();
    void controlFlippers();
    void controlDevices();
};


bool YourRobotController::initialize(SimpleControllerIO* io)
{
    auto body = io->body();
    auto& os = io->os();
    dt = io->timeStep();
    useWheel = false;
    numTrackPairs = 3;
    spacerActuationMode = Link::JointVelocity;
    for(auto& opt : io->options()){
        if(opt == "wheel"){
            useWheel = true;
        } else if(opt == "position"){
            spacerActuationMode = Link::JointDisplacement;
            os << "The joint-position command mode is used." << endl;
        } else if(opt == "velocity"){
            spacerActuationMode = Link::JointVelocity;
            os << "The joint-velocity command mode is used." << endl;
        } else if(opt == "mono1"){
            numTrackPairs = 2;
        }
    }

    string prefix = useWheel ? "SPROCKET_" : "TRACK_";
    const char* suffix[] = { "", "F", "R" };
    for(int i = 0; i < numTrackPairs; ++i){
        trackL[i] = body->link(prefix + "L" + suffix[i]);
        trackR[i] = body->link(prefix + "R" + suffix[i]);
        if(!trackL[i] || !trackR[i]){
            os << "Track pair " << prefix << "L" << suffix[i] << " and "
               << prefix << "R" << suffix[i] << " is incomplete." << endl;
            return false;
        }
        io->enableOutput(trackL[i], Link::JointVelocity);
        io->enableOutput(trackR[i], Link::JointVelocity);
    }

    const char* jointNames[] = { "SPACER_LF", "SPACER_RF", "SPACER_LR", "SPACER_RR" };
    for(int i = 0; i < 2 * (numTrackPairs - 1); ++i){
        auto joint = body->link(jointNames[i]);
        if(!joint){
            os << "Spacer joint " << jointNames[i] << " is not found." << endl;
            return false;
        }
        spacerJoint[i] = joint;
        joint->setActuationMode(spacerActuationMode);
        io->enableIO(joint);
    }

    light = body->findDevice<SpotLight>("LIGHT");
    auto camera = body->findDevice<RangeCamera>("KINECT");
    auto sensor = body->findDevice<RangeSensor>("VLP-16");
    if(!light || !camera || !sensor){
        os << "YourRobotController requires SpotLight LIGHT, RangeCamera KINECT and RangeSensor VLP-16." << endl;
        return false;
    }
    devices[0] = { light, Joystick::A_BUTTON, false };
    devices[1] = { camera, Joystick::B_BUTTON, false };
    devices[2] = { sensor, Joystick::Y_BUTTON, false };
    for(auto& info : devices){
        info.device->on(true);
        info.device->notifyStateChange();
    }

    joystick = io->getOrCreateSharedObject<SharedJoystick>("joystick");
    targetMode = joystick->addMode();

    return true;
}


bool YourRobotController::control()
{
    joystick->updateState(targetMode);
    controlTracks();
    controlFlippers();
    controlDevices();
    return true;
}


void YourRobotController::controlTracks()
{
    double turn = joystick->getPosition(targetMode, Joystick::L_STICK_H_AXIS, 0.2);
    double forward = -joystick->getPosition(targetMode, Joystick::L_STICK_V_AXIS, 0.2);
    double gain = useWheel ? 4.0 : 1.0;
    if(!useWheel){
        forward *= 2.0;
    }
    for(int i = 0; i < numTrackPairs; ++i){
        trackL[i]->dq_target() = gain * (forward + turn);
        trackR[i]->dq_target() = gain * (forward - turn);
    }
}


void YourRobotController::controlFlippers()
{
    for(int i = 0; i < numTrackPairs - 1; ++i){
        int axis = i == 0 ? Joystick::L_TRIGGER_AXIS : Joystick::R_TRIGGER_AXIS;
        int button = i == 0 ? Joystick::L_BUTTON : Joystick::R_BUTTON;
        double velocity = joystick->getButtonState(targetMode, button) ?
            -1.0 : joystick->getPosition(targetMode, axis, 0.2);
        if(i == 0){
            velocity = -velocity;
        }
        for(int j = 0; j < 2; ++j){
            auto joint = spacerJoint[2 * i + j];
            if(spacerActuationMode == Link::JointDisplacement){
                joint->q_target() = joint->q() + velocity * dt;
            } else {
                joint->dq_target() = velocity;
            }
        }
    }
}


void YourRobotController::controlDevices()
{
    for(auto& info : devices){
        bool pressed = joystick->getButtonState(targetMode, info.buttonId);
        bool changed = pressed && !info.prevButtonState;
        info.prevButtonState = pressed;
        if(changed){
            info.device->on(!info.device->on());
        }
        if(info.device == light){
            if(joystick->getPosition(targetMode, Joystick::R_TRIGGER_AXIS) > 0.1){
                light->setBeamWidth(max(0.1f, light->beamWidth() - 0.001f));
                changed = true;
            } else if(joystick->getButtonState(targetMode, Joystick::R_BUTTON)){
                light->setBeamWidth(min(0.7854f, light->beamWidth() + 0.001f));
                changed = true;
            }
        }
        if(changed){
            info.device->notifyStateChange();
        }
    }
}


CNOID_IMPLEMENT_SIMPLE_CONTROLLER_FACTORY(YourRobotController)
