#include "system.h"
#include "mbsimFlexibleBody/flexible_body/1s_21_rcm.h"
#include "mbsim/objects/rigid_body.h"
#include "mbsim/links/joint.h"
#include "mbsim/links/contact.h"
#include "mbsim/frames/fixed_relative_frame.h"
#include "mbsimFlexibleBody/frames/frame_1s.h"
#include "mbsim/contours/point.h"
#include "mbsimFlexibleBody/contours/contour1s_flexible.h"
#include "mbsimFlexibleBody/contours/flexible_band.h"
#include "mbsim/constitutive_laws/constitutive_laws.h"
#include "mbsim/environment.h"
#include "mbsim/functions/kinematics/kinematics.h"
#include "mbsim/observers/contact_observer.h"

#include <openmbvcppinterface/spineextrusion.h>
#include "openmbvcppinterface/sphere.h"
#include <openmbvcppinterface/polygonpoint.h>
using std::literals::operator""sv;

using namespace MBSimFlexibleBody;
using namespace MBSim;
using namespace fmatvec;
using namespace std;

PlanarBeamWithLargeDeflectionSystem::PlanarBeamWithLargeDeflectionSystem(const string &projectName) :
    DynamicSystemSolver(projectName) {

//  Vec grav(3);//"[0.0;-9.81;0.0]");
//  grav(1) = -9.81;
  //getMBSimEnvironment()->setAccelerationOfGravity(grav);

  double l0 = 1.5; // length
  double b0 = 0.1; // width
  double E = 5.e7; // E-Modul  
  double A = b0 * b0; // cross-section area
  double I1 = 1. / 12. * b0 * b0 * b0 * b0; // moment inertia
  double rho = 9.2e2; // density  
  int elements = 4; // number of finite elements

  double mass = 2.; // mass of ball
  double r = 1.e-2; // radius of ball

  FlexibleBody1s21RCM *rod = new FlexibleBody1s21RCM("Rod", true);
  rod->setLength(l0);
  rod->setEModul(E);
  rod->setCrossSectionalArea(A);
  rod->setMomentInertia(I1);
  rod->setDensity(rho);
  rod->setFrameOfReference(this->getFrame("I"));
  rod->setNumberElements(elements);
  Vec q0 = Vec(5 * elements + 3, INIT, 0.);
  for (int i = 1; i <= elements; i++)
    q0(5 * i) = l0 * i / elements;
  rod->setq0(q0);
  this->addObject(rod);

  std::shared_ptr<OpenMBV::SpineExtrusion> cuboid = OpenMBV::ObjectFactory::create<OpenMBV::SpineExtrusion>();
  cuboid->setNumberOfSpinePoints(elements*4+1); // resolution of visualisation
  cuboid->setDiffuseColor(0.26667, 1, 1); // color in (minimalColorValue, maximalColorValue)
  cuboid->setScaleFactor(1.); // orthotropic scaling of cross section
  shared_ptr<vector<shared_ptr<OpenMBV::PolygonPoint> > > rectangle = make_shared<vector<shared_ptr<OpenMBV::PolygonPoint> > >(); // clockwise ordering, no doubling for closure
  shared_ptr<OpenMBV::PolygonPoint>  corner1 = OpenMBV::PolygonPoint::create(b0 * 0.5, b0 * 0.5, 1);
  rectangle->push_back(corner1);
  shared_ptr<OpenMBV::PolygonPoint>  corner2 = OpenMBV::PolygonPoint::create(b0 * 0.5, -b0 * 0.5, 1);
  rectangle->push_back(corner2);
  shared_ptr<OpenMBV::PolygonPoint>  corner3 = OpenMBV::PolygonPoint::create(-b0 * 0.5, -b0 * 0.5, 1);
  rectangle->push_back(corner3);
  shared_ptr<OpenMBV::PolygonPoint>  corner4 = OpenMBV::PolygonPoint::create(-b0 * 0.5, b0 * 0.5, 1);
  rectangle->push_back(corner4);

  cuboid->setContour(rectangle);
  rod->setOpenMBVSpineExtrusion(cuboid);

  Contour1sFlexible *neutral = new Contour1sFlexible("Neutral");
  rod->addContour(neutral);

  FlexibleBand *top = new FlexibleBand("Top");
  vector<double> nodes(elements + 1);
  for (int i = 0; i <= elements; i++)
    nodes[i] = i * l0 / elements;
  top->setNodes(nodes);
  top->setWidth(b0);
  Vec2 RrRP;
  RrRP(0) = 0.5*b0;
  top->setRelativePosition(RrRP);
  top->setContourOfReference(neutral);
  rod->addContour(top);

  RigidBody *ball = new RigidBody("Ball");
  Vec WrOS0B(3, INIT, 0.);
  WrOS0B(0) = l0 * 0.9;
  WrOS0B(1) = b0 * 0.5 + 0.05;
  this->addFrame(new FixedRelativeFrame("B", WrOS0B, SqrMat(3, EYE), this->getFrame("I")));
  ball->setFrameOfReference(this->getFrame("B"));
  ball->setFrameForKinematics(ball->getFrame("C"));
  ball->setMass(mass);
  SymMat Theta(3);
  Theta(0, 0) = 2. / 5. * mass * r * r;
  Theta(1, 1) = 2. / 5. * mass * r * r;
  Theta(2, 2) = 2. / 5. * mass * r * r;
  ball->setInertiaTensor(Theta);
  Mat JacTrans(3, 1, INIT, 0.);
  JacTrans(1, 0) = 1.;
  ball->setTranslation(new LinearTranslation<VecV>(JacTrans));
  Point *point = new Point("Point");
  Vec BR(3, INIT, 0.);
  BR(1) = -r;
  ball->addFrame(new FixedRelativeFrame("P", BR, SqrMat(3, EYE), ball->getFrame("C")));
  point->setFrameOfReference(ball->getFrame("P"));
  ball->addContour(point);
  ball->setGeneralizedInitialVelocity(-0.5);
  this->addObject(ball);

  std::shared_ptr<OpenMBV::Sphere> sphere = OpenMBV::ObjectFactory::create<OpenMBV::Sphere>();
  sphere->setRadius(r);
  sphere->setDiffuseColor(1/3.0, 1, 1);
  ball->setOpenMBVRigidBody(sphere);

  Contact *contact = new Contact("Contact");
  contact->setNormalForceLaw(new UnilateralConstraint);
  contact->setNormalImpactLaw(new UnilateralNewtonImpact(1.0));
  contact->connect(ball->getContour("Point"), rod->getContour("Top"));
  this->addLink(contact);

  ContactObserver *observer = new ContactObserver(contact->getName()+"_Observer");
  addObserver(observer);
  observer->setContact(contact);
  observer->enableOpenMBVContactPoints(1e-2);
  observer->enableOpenMBVNormalForce(_colorRepresentation=OpenMBVArrow::absoluteValue,_scaleLength=1e-2);
  observer->enableOpenMBVTangentialForce(_colorRepresentation=OpenMBVFrictionArrow::stickslip,_scaleLength=1e-2);

//  rod->addFrame(new FixedContourFrame("RJ"));
  rod->addFrame(new Frame1s("RJ"));
  Joint *joint = new Joint("Clamping");
  joint->connect(this->getFrame("I"), rod->getFrame("RJ"));
  joint->setForceDirection(Mat("[1,0; 0,1; 0,0]"sv));
  joint->setForceLaw(new BilateralConstraint);
  joint->setMomentDirection("[0; 0; 1]"sv);
  joint->setMomentLaw(new BilateralConstraint);
  this->addLink(joint);

  setPlotFeatureRecursive(generalizedPosition, true);
  setPlotFeatureRecursive(generalizedVelocity, true);
  setPlotFeatureRecursive(generalizedRelativePosition, true);
  setPlotFeatureRecursive(generalizedRelativeVelocity, true);
  setPlotFeatureRecursive(generalizedForce, true);
}

