#include "system.h"
#include "mbsim/objects/rigid_body.h"
#include "mbsim/environment.h"
#include "mbsim/functions/symbolic_function.h"
#include "mbsim/functions/kinematics/kinematics.h"
#include "mbsim/functions/composite_function.h"
#include "mbsim/observers/frame_observer.h"

#include "openmbvcppinterface/arrow.h"
#include "openmbvcppinterface/cube.h"
#include "openmbvcppinterface/coilspring.h"
using std::literals::operator""sv;

using namespace MBSim;
using namespace fmatvec;
using namespace std;

System::System(const string &projectName) : DynamicSystemSolver(projectName) {

  // Erdbeschleungigung definieren
  Vec g(3);
  g(1)=-9.81;
  getMBSimEnvironment()->setAccelerationOfGravity(g);

  // Parameter der Körper
  double m1 = 3;
  SymMat Theta1(3,EYE);
  double h1 = 2;
  double freq1 = M_PI;
  double freq2 = M_PI/3;
  double v0y = 1;

  RigidBody *body1 = new RigidBody("Box1");
  addObject(body1);

  body1->setMass(m1);
  body1->setInertiaTensor(Theta1);

  body1->setFrameOfReference(getFrame("I"));
  body1->setFrameForKinematics(body1->getFrame("C"));

  IndependentVariable t;
  Vector<Fixed<3>, SymbolicExpression> fexp;
  fexp(0) = sin(freq1*t + M_PI/2);
  fexp(1) = v0y*t;
  fexp(2) = 0;

  auto trans=new MBSim::SymbolicFunction<Vec3(double)>();
  trans->setIndependentVariable(t);
  trans->setDependentFunction(fexp);
  body1->setTranslation(trans);

  SymbolicExpression fexp2 = 5*sin(freq2*t);

  MBSim::SymbolicFunction<double(double)> *f2 = new MBSim::SymbolicFunction<double(double)>();
  f2->setIndependentVariable(t);
  f2->setDependentFunction(fexp2);
  body1->setRotation(new CompositeFunction<RotMat3(double(double))>(new RotationAboutFixedAxis<double>("[0;0;1]"sv), f2));
  body1->setTranslationDependentRotation(true);

  body1->getFrame("C")->setPlotFeature(position, true);
  body1->getFrame("C")->setPlotFeature(angle, true);
  body1->getFrame("C")->setPlotFeature(velocity, true);
  body1->getFrame("C")->setPlotFeature(angularVelocity, true);
  body1->getFrame("C")->setPlotFeature(acceleration, true);
  body1->getFrame("C")->setPlotFeature(angularAcceleration, true);

  FrameObserver *o = new FrameObserver("Observer");
  addObserver(o);
  o->setFrame(body1->getFrame("C"));
  //arrow->setDiffuseColor(1/3.0, 1, 1);
  o->enableOpenMBVVelocity();

  //arrow->setDiffuseColor(0.4, 1, 1);
  o->enableOpenMBVAngularVelocity();

  // ----------------------- Visualisierung in OpenMBV --------------------  
  std::shared_ptr<OpenMBV::Cube> cuboid=OpenMBV::ObjectFactory::create<OpenMBV::Cube>();
  cuboid->setLength(h1);
  cuboid->setDiffuseColor(240./360.,1,1);
  body1->setOpenMBVRigidBody(cuboid);

  // Just to have somtething to integrate ;-)
  RigidBody *body2 = new RigidBody("Rod2");
  addObject(body2);
  body2->setFrameOfReference(getFrame("I"));
  body2->setFrameForKinematics(body2->getFrame("C"));
  body2->setMass(1);
  body2->setInertiaTensor(SymMat3(EYE));
  body2->setTranslation(new LinearTranslation<VecV>("[0; 1; 0]"sv));

  setPlotFeatureRecursive(generalizedPosition, true);
  setPlotFeatureRecursive(generalizedVelocity, true);
}
