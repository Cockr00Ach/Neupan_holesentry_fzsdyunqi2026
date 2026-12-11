// Exercise the production plugin helper with an independent Coulomb-friction plant.
#include "PlanarIntegral.hh"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using PI = rmoss_gazebo::PlanarIntegral;
void check(bool value, const std::string &message)
{ if (!value) throw std::runtime_error(message); }
bool near(double a, double b, double tolerance = 1e-9)
{ return std::abs(a-b) < tolerance; }
double limit(double value, double cap)
{ return std::max(-cap,std::min(cap,value)); }
PI::Config enabled()
{
  PI::Config cfg;
  cfg.gain = {{80.,160.}};
  cfg.integralLimit = {{45.,55.}};
  return cfg;
}

struct Trace { double speed, distance, stopDistance, maximumSpeed; };
Trace plant(unsigned axis, double request, bool integrate)
{
  // Total mass is independently summed from the expanded SDF. Lateral wheel
  // friction uses mu*m*g; rolling longitudinal resistance is lower.
  const double mass = 19.105, friction = axis == 0 ? 20. : .2*mass*9.81;
  const double kp = axis == 0 ? 100. : 200.;
  const double forceCap = axis == 0 ? 100. : 200.;
  const double dt = .001;
  PI controller(integrate ? enabled() : PI::Config{});
  double speed = 0., distance = 0., maximum = 0., atStop = 0., finalTracking = 0.;
  for (unsigned step = 0; step < 8000; ++step)
  {
    const double desired = step < 6000 ? request : 0.;
    PI::Pair target{{0.,0.}}, measured{{0.,0.}}, proportional{{0.,0.}};
    target[axis] = desired; measured[axis] = speed;
    proportional[axis] = limit(kp*(desired-speed),forceCap);
    const auto force = controller.Step(target,measured,proportional,0.,dt,step*dt);
    check(std::abs(force[axis]) <= forceCap+1e-9,"actuator force cap exceeded");
    double next = speed;
    if (!(std::abs(speed)<1e-8 && std::abs(force[axis])<=friction))
    {
      const double resistance = std::copysign(friction,
        std::abs(speed)>1e-8 ? speed : force[axis]);
      next += dt*(force[axis]-resistance)/mass;
      if (speed*next<0. && std::abs(force[axis])<=friction) next = 0.;
    }
    speed = next; distance += speed*dt;
    maximum = std::max(maximum,std::abs(speed));
    if (step==5999) { finalTracking=speed; atStop=distance; }
    if (step>=6000)
      check(near(controller.IntegralWorld()[0],0.) && near(controller.IntegralWorld()[1],0.),
            "zero translation retained a learned force");
  }
  check(std::abs(speed)<1e-7,"robot creeps after stop");
  check(maximum < std::abs(request)*1.05+.005,"unexpected speed overshoot");
  return {finalTracking,atStop,std::abs(distance-atStop),maximum};
}

int main()
{
  try
  {
    PI braking(enabled());
    braking.Step({{1.,0.}},{{0.,0.}},{{0.,0.}},0.,.1,.1);
    braking.Step({{1.,0.}},{{0.,0.}},{{0.,0.}},0.,.1,.2);
    const double learned=braking.IntegralWorld()[0];
    braking.Step({{.25,0.}},{{.25,0.}},{{0.,0.}},0.,.1,.3);
    check(near(braking.IntegralWorld()[0],learned*.25),"deceleration retained old integral force");
    for (unsigned axis : {0u,1u}) for (double request : {-.3,-.15,.15,.3,2.})
    {
      const auto original = plant(axis,request,false);
      const auto corrected = plant(axis,request,true);
      check(std::abs(corrected.speed-request)<.012,"PI failed low/high speed tracking");
      check(std::abs(corrected.speed-request)<std::abs(original.speed-request)*.15,
            "PI did not remove the friction-induced P-only error");
      check(corrected.stopDistance<(std::abs(request)<1. ? .05 : .5),"stop distance grew excessively");
      std::cout << "plant axis=" << axis << " request=" << request
                << " old=" << original.speed << " PI=" << corrected.speed
                << " travelled=" << corrected.distance << " stop_m=" << corrected.stopDistance << '\n';
    }
    // Integrator memory must retain its world direction when chassis axes turn.
    PI controller(enabled());
    for (unsigned i=0;i<1000;++i)
      controller.Step({{.1,.1}},{{0.,0.}},{{10.,20.}},0.,.001,i*.001);
    const auto before=controller.IntegralWorld();
    const double yaw=.7,c=std::cos(yaw),s=std::sin(yaw);
    const PI::Pair rebased{{c*.1+s*.1,-s*.1+c*.1}};
    controller.Step(rebased,rebased,{{0.,0.}},yaw,.001,1.);
    const auto after=controller.IntegralWorld();
    check(near(before[0],after[0]) && near(before[1],after[1]),"turning rotated the world integral");
    // One axis stops while the other continues; no lateral learned push remains.
    const auto stoppedAxis=controller.Step({{0.,.1}},{{0.,.1}},{{0.,0.}},0.,.001,1.001);
    check(near(stoppedAxis[0],0.),"stopped x axis retained force");
    const auto reversed=controller.Step({{0.,-.1}},{{0.,-.1}},{{0.,0.}},0.,.001,1.002);
    check(near(reversed[1],0.),"reversed axis retained old force");
    // A blocked/saturated actuator cannot build hidden energy.
    PI saturated(enabled());
    for (unsigned i=0;i<10000;++i)
      saturated.Step({{2.,2.}},{{0.,0.}},{{100.,200.}},0.,.001,i*.001);
    check(near(saturated.IntegralWorld()[0],0.) && near(saturated.IntegralWorld()[1],0.),
          "saturation wound up integral");
    // Integral force remains bounded even with a persistent physical blockage.
    PI bounded(enabled());
    for (unsigned i=0;i<10000;++i)
      bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,.001,i*.001);
    check(near(bounded.IntegralWorld()[0],45.) && near(bounded.IntegralWorld()[1],55.),
          "integral force limit incorrect");
    const auto paused=bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,0.,10.,true);
    check(near(paused[0],0.) && near(paused[1],0.),"paused simulator applied force");
    check(near(bounded.IntegralWorld()[0],0.) && near(bounded.IntegralWorld()[1],0.),"pause retained integral");
    bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,.001,10.001);
    bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,.001,1.);
    check(near(bounded.IntegralWorld()[0],0.) && near(bounded.IntegralWorld()[1],0.),"backward jump retained integral");
    bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,.001,1.001);
    bounded.Step({{.3,.3}},{{0.,0.}},{{30.,60.}},0.,.001,2.);
    check(near(bounded.IntegralWorld()[0],0.) && near(bounded.IntegralWorld()[1],0.),"forward jump retained integral");
    const auto invalid=bounded.Step({{NAN,0.}},{{0.,0.}},{{0.,0.}},0.,.001,2.001);
    check(near(invalid[0],0.) && near(invalid[1],0.),"nonfinite command escaped");
    // Disabled correction is the original force for every heading.
    PI legacy;
    for (unsigned i=0;i<1000;++i)
    {
      auto force=legacy.Step({{.2,-.3}},{{.1,-.1}},{{10.,-40.}},i*.01,.001,i*.001);
      check(near(force[0],10.) && near(force[1],-40.),"disabled PI changed legacy force");
    }
    std::cout << "All production PlanarIntegral checks passed\n";
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
