#include "system.h"

#include <fmatvec/fmatvec.h>

#include <openmbvcppinterface/ivbody.h>
#include <openmbvcppinterface/frustum.h>
#include <openmbvcppinterface/arrow.h>
#include <openmbvcppinterface/cuboid.h>
#include <openmbvcppinterface/sphere.h>

#include <mbsim/environment.h>
#include <mbsim/frames/fixed_relative_frame.h>
#include <mbsim/objects/rigid_body.h>
#include <mbsim/contours/plane.h>
#include <mbsim/contours/planewithfrustum.h>
#include <mbsim/contours/point.h>
#include <mbsim/links/contact.h>
#include <mbsim/links/maxwell_contact.h>
#include <mbsim/constitutive_laws/constitutive_laws.h>
#include <mbsim/utils/rotarymatrices.h>
#include <mbsim/utils/utils.h>
#include <mbsim/utils/nonlinear_algebra.h>
#include <mbsim/functions/kinetics/kinetics.h>
#include "mbsim/functions/kinematics/kinematics.h"
#include "mbsim/observers/contact_observer.h"
#include "mbsim/observers/maxwell_contact_observer.h"
using std::literals::operator""sv;

using namespace std;
using namespace MBSim;
using namespace fmatvec;

/**
 * \brief Influence function that holds the analytical influence coefficients for a cantilever beam
 */
class CountourCouplingCantileverBeam : public InfluenceFunction {
  public:
    CountourCouplingCantileverBeam(double E_, double I_ ) :
        E(E_), I(I_) {
    }

    virtual ~CountourCouplingCantileverBeam() {
    }

    virtual double operator()(const std::pair<Contour*, ContourFrame*>& firstContourInfo, const std::pair<Contour*, ContourFrame*>& secondContourInfo) {
      Vec2 Arg1 = evalZeta(firstContourInfo);
      Vec2 Arg2 = evalZeta(secondContourInfo);
      double i=Arg1(0);  // it is: i < j
      double j=Arg2(0);
      if(i > j)
      {
        i = Arg2(0);
        j = Arg1(0);
      }

      return fabs((j*i*i - i*i*i/3) / (E*I*2));

    }

  protected:
    double E;
    double I;
};

System::System(const string &projectName, int contactType, int firstBall, int lastBall, const Vec& ReferenceFrameShift) :
    DynamicSystemSolver(projectName) {
  srand((unsigned) time(0));

  /*create reference frame for all objects with the given shift*/
  FixedRelativeFrame* ReferenceFrame = new FixedRelativeFrame(getName()+"RefFrame");
  ReferenceFrame->setRelativePosition(ReferenceFrameShift);
  this->addFrame(ReferenceFrame);

  /*Parameters for the balls*/
  double space = 0.03;  //defines the space between two balls
  double radius = 0.01;
  SymMat ThetaBall(3, EYE);

  /*Parameters for the beam*/
  double length = 2*(space+ 2*radius) + (2*radius+space) * (1+lastBall) ;
  double depth = 2*radius;
  double height = depth;
  double E = 2.1e11; //Youngs modulus
  double I = depth * height * height * height / 12; //Area moment of inertia

  /*Parameters of contact*/
  double mu = 0.5; //friction coefficient

  /*Create Beam-body */
  RigidBody* Beam = new RigidBody("Beam");

  Beam->setFrameOfReference(ReferenceFrame);
  Beam->setMass(1);
  Beam->setInertiaTensor(SymMat(3,EYE));

  this->addObject(Beam);

  /*Add Contour to "Pyramid"*/

  Plane* BeamContour = new Plane("Line");

  //rotation of the plane contour on the upper side of the beam
  double planeRot = M_PI/2;

  //translation of the plane
  Vec planeTrans(3, INIT, 0.);
  planeTrans(1) = height/2;

  Beam->addFrame(new FixedRelativeFrame("P", planeTrans, BasicRotAIKz(planeRot)));
  BeamContour->setFrameOfReference(Beam->getFrame("P"));
  Beam->addContour(BeamContour);

  std::shared_ptr<OpenMBV::Cuboid> openMBVBeam=OpenMBV::ObjectFactory::create<OpenMBV::Cuboid>();
  openMBVBeam->setInitialTranslation(length/2,0,0);
  openMBVBeam->setLength(length,height,depth);
  openMBVBeam->setDrawMethod(OpenMBV::Body::DrawStyle(1));
  Beam->setOpenMBVRigidBody(openMBVBeam);

  /*Add Balls to System*/
  vector<RigidBody*> balls;
  vector<Point*> ballsContours;
  for (int ballIter = 0; ballIter < lastBall-firstBall+1; ballIter++) {

    //generate the name of each ball
    stringstream ballname, framename;
    ballname << "Ball" << ballIter+firstBall;
    framename << "P" << ballIter+firstBall;
    balls.push_back(new RigidBody(ballname.str()));

    //translation of the ball in longitudinal beam direction
    Vec BallInitialTranslation(3, INIT, 0.);

    BallInitialTranslation(0) = 2*(space+ 2*radius) + (ballIter+firstBall) * (space+ 2*radius);
    BallInitialTranslation(1) = height/2. + radius + 0.01;

    SqrMat BallRot(3, EYE);

    FixedRelativeFrame * R = new FixedRelativeFrame(framename.str());
    R->setFrameOfReference(ReferenceFrame);
    R->setRelativePosition(BallInitialTranslation);
    R->setRelativeOrientation(BallRot);

    this->addFrame(R);

    balls[ballIter]->setFrameOfReference(R);
    balls[ballIter]->setMass(1.);
    balls[ballIter]->setInertiaTensor(SymMat(3,EYE));
    balls[ballIter]->setTranslation(new TranslationAlongAxesXYZ<VecV>);
    balls[ballIter]->setGeneralizedInitialVelocity(Vec("[0;-1;0]"sv));

    this->addObject(balls[ballIter]);

    /*Add (point-)contour of the balls*/
    ballname << "SolidContour";
    ballsContours.push_back(new Point(ballname.str()));

    SqrMat CircContourRot(3, EYE);
    Vec pointTrans = Vec(3, INIT, 0.);
    pointTrans(1) = - radius;

    balls[ballIter]->addFrame(new FixedRelativeFrame(framename.str(), pointTrans, CircContourRot));
    ballsContours[ballIter]->setFrameOfReference(balls[ballIter]->getFrame(framename.str()));
    balls[ballIter]->addContour(ballsContours[ballIter]);

    /*Visualization of the balls*/
    std::shared_ptr<OpenMBV::Sphere> openMBVSphere=OpenMBV::ObjectFactory::create<OpenMBV::Sphere>();
    openMBVSphere->setRadius(radius);

    switch (contactType) {
      case 0:
        openMBVSphere->setDrawMethod(OpenMBV::Body::DrawStyle(0));
        openMBVSphere->setDiffuseColor(0.3333,1,0.6666);
        break;
      case 1:
        openMBVSphere->setDrawMethod(OpenMBV::Body::DrawStyle(1));
        openMBVSphere->setDiffuseColor(0,1,0.6666);
        break;
      case 2:
        openMBVSphere->setDrawMethod(OpenMBV::Body::DrawStyle(1));
        openMBVSphere->setDiffuseColor(0.6666,1,1);
        break;
    }
    balls[ballIter]->setOpenMBVRigidBody(openMBVSphere);

    //Add flexibility(stiffness) of balls
//    if (contactType == 0) {
//      FlexibilityInfluenceFunction* ballFlexibility= new FlexibilityInfluenceFunction(ballsContours[ballIter]->getName(), 1e-8);
//      maxwellContact->addContourCoupling(ballsContours[ballIter], ballsContours[ballIter], ballFlexibility);
//
//      //contour coupling between two neighbour-contours
//      if (ballIter % 2 == 1) {
//        ConstantInfluenceFunction* ballCoupling = new ConstantInfluenceFunction(ballsContours[ballIter - 1]->getName(), ballsContours[ballIter]->getName(), 1e-7);
//        maxwellContact->addContourCoupling(ballsContours[ballIter - 1], ballsContours[ballIter], ballCoupling);
//      }
//    }
  }

  std::vector<Contact*> contact;
  MaxwellContact* maxwellContact = 0;

  switch (contactType) {
    case 0: //Maxwell Contact
    {
      maxwellContact = new MaxwellContact("Contact");
      //Debug features

      CountourCouplingCantileverBeam* couplingBeam = new CountourCouplingCantileverBeam(E, I);
      maxwellContact->addContourCoupling(BeamContour, BeamContour, couplingBeam);

      //Force Law (friction)
//      contact->setTangentialForceLaw(new RegularizedSpatialFriction(new LinearRegularizedCoulombFriction(mu)));
      maxwellContact->setTangentialForceLaw(new SpatialCoulombFriction(mu));
      maxwellContact->setTangentialImpactLaw(new SpatialCoulombImpact(mu));
      this->addLink(maxwellContact);
    }
    break;

    case 1: //regularized contact
    {
      for(int k=0; k<balls.size(); k++) {
        contact.push_back(new Contact("Contact_"+to_string(k)));
        double i = 2*(space+ 2*radius);  //this results in the stiffness of the first ball
        contact[k]->setNormalForceLaw(new RegularizedUnilateralConstraint(new LinearRegularizedUnilateralConstraint(3*E*I/ (i*i*i), 0)));
        contact[k]->setTangentialForceLaw(new RegularizedSpatialFriction(new LinearRegularizedCoulombFriction(mu)));
        this->addLink(contact[k]);
      }
    }
    break;

    case 2:
    {
      for(int k=0; k<balls.size(); k++) {
        contact.push_back(new Contact("Contact_"+to_string(k)));
        contact[k]->setNormalForceLaw(new UnilateralConstraint);
        contact[k]->setNormalImpactLaw(new UnilateralNewtonImpact(1.));
        contact[k]->setTangentialForceLaw(new SpatialCoulombFriction(mu));
        contact[k]->setTangentialImpactLaw(new SpatialCoulombImpact(mu));
        this->addLink(contact[k]);
      }
    }
    break;
    default:
      throwError("No valid contactType chosen.");
  }

  for (size_t k = 0; k < balls.size(); k++) {
    stringstream contactname;
    contactname << "Contact_Beam_" << ballsContours[k]->getName();

   if(contactType==0)
     maxwellContact->connect(BeamContour, ballsContours[k]);
    else
      contact[k]->connect(BeamContour, ballsContours[k]);
  }

  if(maxwellContact) {
    //fancy stuff
    MaxwellContactObserver *observer = new MaxwellContactObserver("Observer");
    addObserver(observer);
    observer->setMaxwellContact(maxwellContact);
    observer->enableOpenMBVContactPoints(1.,false);
    observer->enableOpenMBVNormalForce(_colorRepresentation=OpenMBVArrow::absoluteValue,_scaleLength=0.00001);
    observer->enableOpenMBVTangentialForce(_colorRepresentation=OpenMBVFrictionArrow::stickslip,_scaleLength=0.001);
  }

  for(size_t i=0; i<contact.size(); i++) {
    //fancy stuff
    ContactObserver *observer = new ContactObserver("Observer_"+to_string(i));
    addObserver(observer);
    observer->setContact(contact[i]);
    observer->enableOpenMBVContactPoints(1.,false);
    observer->enableOpenMBVNormalForce(_colorRepresentation=OpenMBVArrow::absoluteValue,_scaleLength=0.00001);
    observer->enableOpenMBVTangentialForce(_colorRepresentation=OpenMBVFrictionArrow::stickslip,_scaleLength=0.001);
  }

  //fancy stuff

  setPlotFeatureRecursive(generalizedPosition, true);
  setPlotFeatureRecursive(generalizedVelocity, true);
  setPlotFeatureRecursive(generalizedRelativePosition, true);
  setPlotFeatureRecursive(generalizedRelativeVelocity, true);
  setPlotFeatureRecursive(generalizedForce, true);
}
