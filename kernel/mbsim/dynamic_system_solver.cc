/* Copyright (C) 2004-2018 MBSim Development Team
 *
 * This library is free software; you can redistribute it and/or 
 * modify it under the terms of the GNU Lesser General Public 
 * License as published by the Free Software Foundation; either 
 * version 2.1 of the License, or (at your option) any later version. 
 *  
 * This library is distributed in the hope that it will be useful, 
 * but WITHOUT ANY WARRANTY; without even the implied warranty of 
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU 
 * Lesser General Public License for more details. 
 *  
 * You should have received a copy of the GNU Lesser General Public 
 * License along with this library; if not, write to the Free Software 
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301 USA
 *
 * Contact: martin.o.foerg@googlemail.com
 */

#include <config.h>
#include <boost/core/demangle.hpp>
#include <boost/scope_exit.hpp>
#include "mbsim/dynamic_system_solver.h"
#include "mbsim/modelling_interface.h"
#include "mbsim/frames/frame.h"
#include "mbsim/contours/contour.h"
#include "mbsim/links/link.h"
#include "mbsim/graph.h"
#include "mbsim/objects/object.h"
#include "mbsim/observers/observer.h"
#include "mbsim/constraints/constraint.h"
#include "mbsim/utils/eps.h"
#include <mbsim/environment.h>
#include <mbsim/objectfactory.h>
#include "mbsim/utils/nonlinear_algebra.h"
#include "mbsim/links/initial_condition.h"

#include <mbxmlutilshelper/thislinelocation.h>
#include <hdf5serie/file.h>
#include <hdf5serie/simpleattribute.h>
#include <hdf5serie/simpledataset.h>
#include <limits>
#include <csignal>

#include "openmbvcppinterface/group.h"

//#ifdef _OPENMP
//#include <omp.h>
//#endif

using namespace std;
using namespace fmatvec;
using namespace MBXMLUtils;
using namespace xercesc;

namespace {
  ThisLineLocation loc;
  boost::filesystem::path installPath() {
    return boost::filesystem::canonical(loc()).parent_path().parent_path();
  }
}

namespace MBSim {
  double tP = 20.0;
  bool gflag = false;

  atomic<bool> DynamicSystemSolver::exitRequest = false;
  atomic<bool> DynamicSystemSolver::silentExit = false;

  MBSIM_OBJECTFACTORY_REGISTERCLASS(MBSIM, DynamicSystemSolver)

  class ConstraintResiduum : public Function<fmatvec::Vec(fmatvec::Vec)> {
    public:
      ConstraintResiduum(DynamicSystemSolver *dss_) : dss(dss_) {}
      fmatvec::Vec operator()(const fmatvec::Vec &la) override;
      void setHomotopyParameter(double a) { alpha = a; }
    private:
      DynamicSystemSolver *dss;
      double alpha = 1; // homotopy-parameter
  };

  class ConstraintJacobian : public Function<fmatvec::SqrMat(fmatvec::Vec)> {
    public:
      ConstraintJacobian(DynamicSystemSolver *dss_) : dss(dss_) {}
      fmatvec::SqrMat operator()(const fmatvec::Vec &la) override;
      void setHomotopyParameter(double a) { alpha = a; }
    private:
      DynamicSystemSolver *dss;
      double alpha = 1; // homotopy-parameter
  };

  Vec DynamicSystemSolver::Residuum::operator()(const Vec &z) {
    sys->setState(z);
    sys->resetUpToDate();
    return sys->evalzd();
  }

  DynamicSystemSolver::DynamicSystemSolver(const string &name) : Group(name), t(0), dt(0), maxIter(10000), highIter(1000), maxDampingSteps(3), iterc(0), iteri(0), lmParm(0.001), smoothSolver(direct), contactSolver(fixedpoint), impactSolver(fixedpoint), stopIfNoConvergence(false), dropContactInfo(false), useOldla(true), numJac(false), checkGSize(true), limitGSize(500), peds(false), tolProj(1e-12), alwaysConsiderContact(true), inverseKinetics(false), initialProjection(true), determineEquilibriumState(false), useConstraintSolverForPlot(false), updT(true), updrdt(true), updM(true), updLLM(true), updwb(true), updg(true), updgd(true), updG(true), updbc(true), updbi(true), updsv(true), updzd(true), updla(true), updLa(true), upddq(true), upddu(true), upddx(true), useSmoothSolver(false), qdequ(true), READZ0(false), truncateSimulationFiles(true), facSizeGs(1) {
    for(int i=0; i<2; i++) {
      updh[i] = true;
      updr[i] = true;
      updJrla[i] = true;
      updW[i] = true;
      updV[i] = true;
    }
    constructor();
  }

  DynamicSystemSolver::~DynamicSystemSolver() {
    // Now we also delete the DynamicSystem's which exists before "reorganizing hierarchie" takes place.
    // Note all other containers are readded to DynamicSystemSolver and deleted by the dtor of
    // DynamicSystem (a base class of DynamicSystemSolver).
    for (unsigned int i = 0; i < dynamicsystemPreReorganize.size(); i++)
      delete dynamicsystemPreReorganize[i];
  }

  void DynamicSystemSolver::initialize() {

    std::string InitStageStrings[] = {
      "resolveStringRef",
      "preInit",
      "plotting",
      "unknownStage",
    };

    for (int stage = 0; stage < LASTINITSTAGE; stage++) {
      DynamicSystemSolver::throwIfExitRequested();
      msg(Info) << "Initializing stage " << stage << "/" << LASTINITSTAGE - 1 << " \"" << InitStageStrings[stage] << "\" " << endl;
      init((InitStage) stage, InitConfigSet());
      msg(Info) << "Done initializing stage " << stage << "/" << LASTINITSTAGE - 1 << endl;
    }
  }

  void DynamicSystemSolver::init(InitStage stage, const InitConfigSet &config) {
    if(stage==resolveStringRef) {
      // Set the ds member variable of all elements recursively (for the user defined elements)
      // This should be one of the very first actions, e.g. to enable element to access the Environment of ds during initialization.
      setDynamicSystemSolver(this);

      Group::init(stage, config);
    }
    else if (stage == unknownStage) {
      vector<Element*> eleList;

      vector<Object*> objList;
      buildListOfObjects(objList);

      vector<Frame*> frmList;
      buildListOfFrames(frmList);

      vector<Contour*> cntList;
      buildListOfContours(cntList);

      vector<Link*> lnkList;
      buildListOfLinks(lnkList);

      vector<Constraint*> crtList;
      buildListOfConstraints(crtList);

      vector<ModellingInterface*> modellList;
      buildListOfModels(modellList);
      if (modellList.size()) {
        do {
          modellList[0]->processModellList(modellList, objList, lnkList);
        } while (modellList.size());
      }

      vector<Link*> iKlnkList;
      buildListOfInverseKineticsLinks(iKlnkList);

      vector<Observer*> obsrvList;
      buildListOfObservers(obsrvList);

      buildListOfDynamicSystems(dynamicsystemPreReorganize);

      clearElementLists();

      /****** reorganize ******/

      for (unsigned int i = 0; i < frmList.size(); i++) {
        frmList[i]->setName("Frame_"+to_string(i)); // just a unique local name
        addFrame(frmList[i]);
      }
      for (unsigned int i = 0; i < cntList.size(); i++) {
        cntList[i]->setName("Contour_"+to_string(i)); // just a unique local name
        addContour(cntList[i]);
      }
      for (unsigned int i = 0; i < lnkList.size(); i++) {
        lnkList[i]->setName("Link_"+to_string(i)); // just a unique local name
        addLink(lnkList[i]);
      }
      for (unsigned int i = 0; i < crtList.size(); i++) {
        crtList[i]->setName("Constraint_"+to_string(i)); // just a unique local name
        addConstraint(crtList[i]);
      }
      for (unsigned int i = 0; i < iKlnkList.size(); i++) {
        iKlnkList[i]->setName("InverseKinetic_"+to_string(i)); // just a unique local name
        addInverseKineticsLink(iKlnkList[i]);
      }
      for (unsigned int i = 0; i < obsrvList.size(); i++) {
        obsrvList[i]->setName("Observer_"+to_string(i)); // just a unique local name
        addObserver(obsrvList[i]);
      }

     for (unsigned int i = 0; i < objList.size(); i++)
       eleList.push_back(objList[i]);
     for (unsigned int i = 0; i < crtList.size(); i++)
       eleList.push_back(crtList[i]);

      /* now objects: these are much more complex since we must build a graph */

      /* matrix of body dependencies */
      SqrMat A(eleList.size(), INIT, 0.);
      for (unsigned int i = 0; i < eleList.size(); i++) {

        vector<Element*> parentElement = eleList[i]->getDependencies();

        for (unsigned int h = 0; h < parentElement.size(); h++) {
          bool foundBody = false;
          unsigned int j;
          for (j = 0; j < eleList.size(); j++) {
            if (eleList[j] == parentElement[h]) {
              foundBody = true;
              break;
            }
          }

          if (foundBody) {
            A(i, j) = 2; // 2 means predecessor
            A(j, i) = 1; // 1 means successor
          }
        }
      }

      vector<Graph*> bufGraph;
      int nt = 0;
      for (int i = 0; i < A.size(); i++) {
        double a = max(A.T().col(i));
        if (a > 0 && fabs(A(i, i) + 1) > epsroot) { // root of relativ kinematics
          Graph *graph = new Graph("InvisibleGraph_"+to_string(nt++));
          addToGraph(graph, A, i, eleList);
          bufGraph.push_back(graph);
        }
        else if (fabs(a) < epsroot) { // absolut kinematics
          Object *obj = dynamic_cast<Object*>(eleList[i]);
          if(obj) {
            eleList[i]->setName("Object_absolute_"+to_string(i)); // just a unique local name
            addObject(obj);
          }
        }
      }

      for (unsigned int i = 0; i < bufGraph.size(); i++)
        addGroup(bufGraph[i]);

      calcqSize();
      setqInd(0);
      for(int i=0; i<2; i++) {
        calcuSize(i);
        setuInd(0, i);
        sethSize(uSize[i], i);
        sethInd(0, i);
      }

      calcsvSize(); // needs to be called before setUpLinks
      setUpLinks(); // take care: some calc*Size functions must be called before, some after setUplinks

      calcxSize();
      setxInd(0);

      zSize = qSize + uSize[0] + xSize;

      calclaInverseKineticsSize();
      calcbInverseKineticsSize();

      calcisSize();
      calclaSize(0); // needs to be called after setUpLinks
      calcgSize(0); // needs to be called after setUpLinks
      calcgdSize(0); // needs to be called after setUpLinks
      calcrFactorSize(0); // needs to be called after setUpLinks
      setsvInd(0);

      calcLinkStatusSize(); // needs to be called after setUpLinks
      calcLinkStatusRegSize(); // needs to be called after setUpLinks

      msg(Info) << "qSize = " << qSize << endl;
      msg(Info) << "uSize = " << uSize[0] << endl;
      msg(Info) << "xSize = " << xSize << endl;
      msg(Info) << "hSize = " << hSize[0] << endl;
      msg(Info) << "isSize = " << isSize << endl;
      msg(Info) << "gSize = " << gSize << endl;
      msg(Info) << "gdSize = " << gdSize << endl;
      msg(Info) << "laSize = " << laSize << endl;
      msg(Info) << "svSize = " << svSize << endl;
      msg(Info) << "uSize[1] = " << uSize[1] << endl;
      msg(Info) << "hSize[1] = " << hSize[1] << endl;
      msg(Info) << "LinkStatusSize = " << LinkStatusSize << endl;
      msg(Info) << "LinkStatusRegSize = " << LinkStatusRegSize << endl;

      // Set the ds member variable of all elements recursively (this includes now generated elements of the graph)
      setDynamicSystemSolver(this);

      MParent.resize(getuSize(0));
      TParent.resize(getqSize(), getuSize());
      LLMParent.resize(getuSize(0));
      WParent[0].resize(getuSize(0), getlaSize());
      VParent[0].resize(getuSize(0), getlaSize());
      WParent[1].resize(getuSize(1), getlaSize());
      VParent[1].resize(getuSize(1), getlaSize());
      wbParent.resize(getlaSize());
      laParent.resize(getlaSize());
      LaParent.resize(getlaSize());
      rFactorParent.resize(getlaSize());
      sParent.resize(getlaSize());
      if (contactSolver == rootfinding or impactSolver == rootfinding)
        resParent.resize(getlaSize());
      curisParent.resize(getisSize());
      nextisParent.resize(getisSize());
      gParent.resize(getgSize());
      gdParent.resize(getgdSize());
      zParent.resize(getzSize());
      zdParent.resize(getzSize());
      dqParent.resize(getqSize());
      duParent.resize(getuSize());
      dxParent.resize(getxSize());
      hParent[0].resize(getuSize(0));
      hParent[1].resize(getuSize(1));
      rParent[0].resize(getuSize(0));
      rParent[1].resize(getuSize(1));
      JrlaParent[0].resize(getuSize(0), getlaSize());
      JrlaParent[1].resize(getuSize(1), getlaSize());
      rdtParent.resize(getuSize(0));
      svParent.resize(getsvSize());
      jsvParent.resize(getsvSize());
      LinkStatusParent.resize(getLinkStatusSize());
      LinkStatusRegParent.resize(getLinkStatusRegSize());
      WInverseKineticsParent.resize(hSize[1], laInverseKineticsSize);
      bInverseKineticsParent.resize(bInverseKineticsSize, laInverseKineticsSize);
      laInverseKineticsParent.resize(laInverseKineticsSize);
      corrParent.resize(getlaSize());

      updateMRef(MParent);
      updateTRef(TParent);
      updateLLMRef(LLMParent);

      updatesvRef(svParent);
      updatejsvRef(jsvParent);
      updateLinkStatusRef(LinkStatusParent);
      updateLinkStatusRegRef(LinkStatusRegParent);
      updatezRef(zParent);
      updatezdRef(zdParent);
      updatedxRef(dxParent);
      updatedqRef(dqParent);
      updateduRef(duParent);
      updatelaRef(laParent);
      updateLaRef(LaParent);
      updateInternalStateRef(curisParent, nextisParent);
      updategRef(gParent);
      updategdRef(gdParent);
      updatehRef(hParent[0], 0);
      updaterRef(rParent[0], 0);
      updateJrlaRef(JrlaParent[0], 0);
      updaterdtRef(rdtParent);
      updatehRef(hParent[1], 1);
      updaterRef(rParent[1], 1);
      updateJrlaRef(JrlaParent[1], 1);
      updateWRef(WParent[0], 0);
      updateWRef(WParent[1], 1);
      updateVRef(VParent[0], 0);
      updateVRef(VParent[1], 1);
      updatewbRef(wbParent);

      updatelaInverseKineticsRef(laInverseKineticsParent);
      updateWInverseKineticsRef(WInverseKineticsParent);
      updatebInverseKineticsRef(bInverseKineticsParent);

      if (contactSolver == rootfinding or impactSolver == rootfinding)
        updateresRef(resParent);
      updaterFactorRef(rFactorParent);

      if (smoothSolver == directNonlinear || contactSolver == directNonlinear) {
        // allocate residum function and newton solver for directNonlinear solver
        constraintResiduum.reset(new ConstraintResiduum(this));
        constraintJacobian.reset(new ConstraintJacobian(this));
        nonlinearConstraintNewtonSolver.reset(new MultiDimNewtonMethod(constraintResiduum.get(), constraintJacobian.get()));
        nonlinearConstraintNewtonSolver->setMaximumNumberOfIterations(ds->getMaxIter());
        nonlinearConstraintNewtonSolver->setTolerance(ds->getDynamicSystemSolverTolerance());
        nonlinearConstraintNewtonSolver->setLinearAlgebra(1); // use slvLS as linear solver
      }

      // smooth solver specific settings
      msg(Debug) << "  use smooth solver \'" << getSolverInfo() << "\' for smooth situations" << endl;
      if (smoothSolver == GaussSeidel)
        solveSmooth_ = &DynamicSystemSolver::solveConstraintsGaussSeidel;
      else if (smoothSolver == direct)
        solveSmooth_ = &DynamicSystemSolver::solveConstraintsLinearEquations;
      else if (smoothSolver == directNonlinear)
        solveSmooth_ = &DynamicSystemSolver::solveConstraintsNonlinearEquations;
      else if (smoothSolver == fixedpoint)
        solveSmooth_ = &DynamicSystemSolver::solveConstraintsFixpointSingle;
      else if (smoothSolver == rootfinding)
        solveSmooth_ = &DynamicSystemSolver::solveConstraintsRootFinding;
      else
        throwError("(DynamicSystemSolver::init()): Unknown smooth solver");

      // contact solver specific settings
      msg(Debug) << "  use contact solver \'" << getSolverInfo() << "\' for contact situations" << endl;
      if (contactSolver == GaussSeidel)
        solveConstraints_ = &DynamicSystemSolver::solveConstraintsGaussSeidel;
      else if (contactSolver == direct) {
        solveConstraints_ = &DynamicSystemSolver::solveConstraintsLinearEquations;
        msg(Info) << "The selected contact solver 'direct' is only valid for bilateral constrained systems!" << endl;
      }
      else if (contactSolver == directNonlinear) {
        solveConstraints_ = &DynamicSystemSolver::solveConstraintsNonlinearEquations;
        msg(Info) << "The selected contact solver 'directNonlinear' is only valid for bilateral constrained systems!" << endl;
      }
      else if (contactSolver == fixedpoint)
        solveConstraints_ = &DynamicSystemSolver::solveConstraintsFixpointSingle;
      else if (contactSolver == rootfinding)
        solveConstraints_ = &DynamicSystemSolver::solveConstraintsRootFinding;
      else
        throwError("(DynamicSystemSolver::init()): Unknown contact solver");

      // impact solver specific settings
      msg(Debug) << "  use impact solver \'" << getSolverInfo() << "\' for impact situations" << endl;
      if (impactSolver == GaussSeidel)
        solveImpacts_ = &DynamicSystemSolver::solveImpactsGaussSeidel;
      else if (impactSolver == direct) {
        solveImpacts_ = &DynamicSystemSolver::solveImpactsLinearEquations;
        msg(Info) << "The selected impact solver 'direct' is only valid for bilateral constrained systems!" << endl;
      }
      else if (impactSolver == directNonlinear) {
        solveImpacts_ = &DynamicSystemSolver::solveImpactsNonlinearEquations;
        msg(Info) << "The selected impact solver 'directNonlinear' is only valid for bilateral constrained systems!" << endl;
      }
      else if (impactSolver == fixedpoint)
        solveImpacts_ = &DynamicSystemSolver::solveImpactsFixpointSingle;
      else if (impactSolver == rootfinding)
        solveImpacts_ = &DynamicSystemSolver::solveImpactsRootFinding;
      else
        throwError("(DynamicSystemSolver::init()): Unknown impact solver");

      Group::init(stage, config);

      setUpObjectsWithNonConstantMassMatrix();
    }
    else if (stage == preInit) {
      if(contactSolver==unknownSolver)
        throwError("(DynamicSystemSolver::init): constraint solver unknown");
      if(impactSolver==unknownSolver)
        throwError("(DynamicSystemSolver::init): impact solver unknown");
      if (inverseKinetics)
        setUpInverseKinetics();
      Group::init(stage, config);
    }
    else if (stage == plotting) {
      plottedRows = 0;
      plottingTask = false;

      // We do not use getPath here since separateFilePerGroup is only allowed per Group and all parents of Group's
      // are also Group's (DynamicSystem's) -> Skip the Group[...] for each sub path.
      // We can walk to the top here since stage plotting is done before reorganizeHierarchy.
      string fileName="mbsh5";
      const DynamicSystem *ds=this;
      while(ds) {
        fileName=ds->getName()+"."+fileName;
        ds=static_cast<const DynamicSystem*>(ds->getParent());
      }
      // create new plot file (cast needed because of the inadequacy of the HDF5 C++ interface?)
      auto curCompressionLevel=H5::File::getDefaultCompression();
      auto curChunkSize=H5::File::getDefaultChunkSize();
      auto curCacheSize=H5::File::getDefaultCacheSize();
      BOOST_SCOPE_EXIT(curChunkSize, curCompressionLevel, curCacheSize) {
        H5::File::setDefaultCompression(curCompressionLevel);
        H5::File::setDefaultChunkSize(curChunkSize);
        H5::File::setDefaultCacheSize(curCacheSize);
      } BOOST_SCOPE_EXIT_END
      H5::File::setDefaultCompression(compressionLevel);
      H5::File::setDefaultChunkSize(chunkSize);
      H5::File::setDefaultCacheSize(cacheSize);
      if(plotFeature[plotRecursive])
        hdf5File = std::make_shared<H5::File>(fileName, H5::File::writeWithRename);

      Group::init(stage, config);

      if (plotFeature[openMBV]) {
        // add MBSimEnvironment OpenMBV objects
        auto envs=getMBSimEnvironment()->getOpenMBVObjects();
        if(!envs.empty()) {
          auto openmbvEnv=OpenMBV::ObjectFactory::create<OpenMBV::Group>();
          openmbvEnv->setName("environments");
          getOpenMBVGrp()->addObject(openmbvEnv);
          for(auto env : envs) {
            env->setEnvironment(true);
            openmbvEnv->addObject(env);
          }
        }
        // write openmbv files
        getOpenMBVGrp()->write(true, truncateSimulationFiles, embedOmbvxInH5);
      }

      // copy the content of the .buildInfo.json file to the HDF5 file:
      // This file contains the git commit IDs of the used mbsim-env build.
      // Hence, the HDF5 file contains the full information about the source code (version) which was used to generate the HDF5 file.
      if(boost::filesystem::exists(installPath()/".buildInfo.json") && plotGroup) {
        H5::SimpleAttribute<string> *attr=plotGroup->createChildAttribute<H5::SimpleAttribute<string>>("mbsimenv_buildInfo")();
        ifstream f(installPath()/".buildInfo.json");
        string content((istreambuf_iterator<char>(f)), istreambuf_iterator<char>());
        attr->write(content);
      }
    }
    else
      Group::init(stage, config);
  }

  int DynamicSystemSolver::solveConstraintsFixpointSingle() {
    updaterFactors();

    checkConstraintsForTermination();
    if (term)
      return 0;

    int iter, level = 0;
    int checkTermLevel = 0;

    for (iter = 1; iter <= maxIter; iter++) {

      if (level < decreaseLevels.size() && iter > decreaseLevels(level)) {
        level++;
        decreaserFactors();
        msg(Warn) << "decreasing r-factors at iter = " << iter << endl;
      }

      Group::solveConstraintsFixpointSingle();

      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkConstraintsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  int DynamicSystemSolver::solveImpactsFixpointSingle() {
    updaterFactors();

    checkImpactsForTermination();
    if (term)
      return 0;

    int iter, level = 0;
    int checkTermLevel = 0;

    for (iter = 1; iter <= maxIter; iter++) {

      if (level < decreaseLevels.size() && iter > decreaseLevels(level)) {
        level++;
        decreaserFactors();
        msg(Warn) << "decreasing r-factors at iter = " << iter << endl;
      }

      Group::solveImpactsFixpointSingle();

      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkImpactsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  int DynamicSystemSolver::solveConstraintsGaussSeidel() {
    checkConstraintsForTermination();
    if (term)
      return 0;

    int iter;
    int checkTermLevel = 0;

    for (iter = 1; iter <= maxIter; iter++) {
      Group::solveConstraintsGaussSeidel();
      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkConstraintsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  int DynamicSystemSolver::solveImpactsGaussSeidel() {
    checkImpactsForTermination();
    if (term)
      return 0;

    int iter;
    int checkTermLevel = 0;

    for (iter = 1; iter <= maxIter; iter++) {
      Group::solveImpactsGaussSeidel();
      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkImpactsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  int DynamicSystemSolver::solveConstraintsRootFinding() {
    updaterFactors();

    int iter;
    int checkTermLevel = 0;

    updateresRef(resParent);
    Group::solveConstraintsRootFinding();

    double nrmf0 = nrm2(res);
    Vec res0 = res;

    checkConstraintsForTermination();
    if (term)
      return 0;

    DiagMat I(la.size(), INIT, 1);
    for (iter = 1; iter <= maxIter; iter++) {

      if (Jprox.size() != la.size())
        Jprox.resize(la.size(), NONINIT);

      if (numJac) {
        for (int j = 0; j < la.size(); j++) {
          const double xj = la(j);
          double dx = epsroot / 2.;
          
          do
            dx += dx;
          while (fabs(xj + dx - la(j)) < epsroot);

          la(j) += dx;
          Group::solveConstraintsRootFinding();
          la(j) = xj;
          Jprox.set(j, (res - res0) / dx);
        }
      }
      else
        jacobianConstraints();

      Vec dx = slvLS(Jprox, res0);

      Vec La_old = la;
      double alpha = 1;
      double nrmf = 1;
      for (int k = 0; k < maxDampingSteps; k++) {
        la = La_old - alpha * dx;
        Group::solveConstraintsRootFinding();
        nrmf = nrm2(res);
        if (nrmf < nrmf0)
          break;

        alpha *= .5;
      }
      nrmf0 = nrmf;
      res0 = res;

      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkConstraintsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  int DynamicSystemSolver::solveImpactsRootFinding() {
    updaterFactors();

    int iter;
    int checkTermLevel = 0;
    
    updateresRef(resParent);
    Group::solveImpactsRootFinding();

    double nrmf0 = nrm2(res);
    Vec res0 = res;

    checkImpactsForTermination();
    if (term)
      return 0;

    for (iter = 1; iter <= maxIter; iter++) {

      if (Jprox.size() != La.size())
        Jprox.resize(La.size(), NONINIT);

      if (numJac) {
        for (int j = 0; j < La.size(); j++) {
          const double xj = La(j);
          double dx = .5 * epsroot;
          
          do
            dx += dx;
          while (fabs(xj + dx - La(j)) < epsroot);
          
          La(j) += dx;
          Group::solveImpactsRootFinding();
          La(j) = xj;
          Jprox.set(j, (res - res0) / dx);
        }
      }
      else
        jacobianImpacts();

      Vec dx = slvLS(Jprox, res0);

      Vec La_old = La;
      double alpha = 1.;
      double nrmf = 1;
      for (int k = 0; k < maxDampingSteps; k++) {
        La = La_old - alpha * dx;
        Group::solveImpactsRootFinding();
        nrmf = nrm2(res);
        if (nrmf < nrmf0)
          break;
        alpha *= .5;
      }
      nrmf0 = nrmf;
      res0 = res;

      if (checkTermLevel >= checkTermLevels.size() || iter > checkTermLevels(checkTermLevel)) {
        checkTermLevel++;
        checkImpactsForTermination();
        if (term)
          break;
      }
    }
    return iter;
  }

  void DynamicSystemSolver::checkConstraintsForTermination() {
    term = true;

    for (vector<Link*>::iterator i = linkSetValuedActive.begin(); i != linkSetValuedActive.end(); ++i) {
      (**i).checkConstraintsForTermination();
      if (term == false) {
        return;
      }
    }
  }

  void DynamicSystemSolver::checkImpactsForTermination() {
    term = true;

    for (vector<Link*>::iterator i = linkSetValuedActive.begin(); i != linkSetValuedActive.end(); ++i) {
      (**i).checkImpactsForTermination();
      if (term == false)
        return;
    }
  }

  void DynamicSystemSolver::updateh(int j) {
    h[j].init(0);
    Group::updateh(j);
    updh[j] = false;
  }

  Mat DynamicSystemSolver::dhdq(int lb, int ub) {
    throwError("DynamicSystemSolver::dhdq not implemented.");
//    if (lb != 0 || ub != 0) {
//      assert(lb >= 0);
//      assert(ub <= qSize);
//    }
//    else if (lb == 0 && ub == 0) {
//      lb = 0;
//      ub = qSize;
//    }
//    double delta = epsroot;
//    Mat J(hSize[0], qSize, INIT, 0.0);
//    throw;
//    updateg();
//    updategd();
//    updateT();
//    updateh();
//    Vec hOld = h[0];
//    for (int i = lb; i < ub; i++) {
//      double qtmp = q(i);
//      q(i) += delta;
//      updateg();
//      updategd();
//      updateT();
//      updateh();
//      J.col(i) = (h[0] - hOld) / delta;
//      q(i) = qtmp;
//    }
//    h[0] = hOld;
//
//    updateg();
//    updategd();
//    updateT();
//    updateh();
//
//    return J;
  }

  Mat DynamicSystemSolver::dhdu(int lb, int ub) {
    throwError("DynamicSystemSolver::dhdu not implemented.");
//    if (lb != 0 || ub != 0) {
//      assert(lb >= 0);
//      assert(ub <= uSize[0]);
//    }
//    else if (lb == 0 && ub == 0) {
//      lb = 0;
//      ub = uSize[0];
//    }
//    double delta = epsroot;
//    Mat J(hSize[0], uSize[0], INIT, 0.0);
//    throw;
//    updateg();
//    updategd();
//    updateT();
//    updateh();
//    Vec hOld = h[0];
//    for (int i = lb; i < ub; i++) {
//      //msg(Info) << "bin bei i=" << i << endl;
//      double utmp = u(i);
//      u(i) += delta;
//      //updateg();
//      updategd();
//      //updateT();
//      updateh();
//      J.col(i) = (h[0] - hOld) / delta;
//      u(i) = utmp;
//    }
//    h[0] = hOld;
//    updategd();
//    updateh();
//
//    return J;
  }

  Mat DynamicSystemSolver::dhdx() {
    throwError("Internal error");
  }

  Vec DynamicSystemSolver::dhdt() {
    throwError("Internal error");
  }

  void DynamicSystemSolver::updateT() {
    Group::updateT();
    updT = false;
  }

  void DynamicSystemSolver::updateM() {
    Group::updateM();
    updM = false;
  }

  void DynamicSystemSolver::updateLLM() {
    Group::updateLLM();
    updLLM = false;
  }

  void DynamicSystemSolver::updater(int j) {
    r[j] = evalV(j) * evalla(); // cannot be called locally (hierarchically), because this adds some values twice to r for tree structures
    Group::updater(j);
    updr[j] = false;
  }

  void DynamicSystemSolver::updateJrla(int j) {
    evalla();
    Jrla[j] = evalV(j);
    Group::updateJrla(j);
    updJrla[j] = false;
  }

  void DynamicSystemSolver::updaterdt() {
    rdt = evalV() * evalLa(); // cannot be called locally (hierarchically), because this adds some values twice to r for tree structures
    updrdt = false;
  }

  void DynamicSystemSolver::updatewb() {
    wb.init(0);
    Group::updatewb();
    updwb = false;
  }

  void DynamicSystemSolver::updateg() {
    Group::updateg();
    updg = false;
  }

  void DynamicSystemSolver::updategd() {
    Group::updategd();
    updgd = false;
  }

  void DynamicSystemSolver::updateW(int j) {
    W[j].init(0);
    Group::updateW(j);
    updW[j] = false;
  }

  void DynamicSystemSolver::updateV(int j) {
    V[j] = evalW(j);
    Group::updateV(j);
    updV[j] = false;
  }

  void DynamicSystemSolver::updatezd() {
    Group::updatezd();
    updzd = false;
  }

  void DynamicSystemSolver::computeInitialCondition() {
    resetUpToDate();
    checkActive(1);
    checkActive(2);
    calclaSize(3);
    calcrFactorSize(3);
    updateWRef(WParent[0], 0);
    updateJrlaRef(JrlaParent[0], 0);
    updateVRef(VParent[0], 0);
    updatelaRef(laParent);
    updatewbRef(wbParent);
    updaterFactorRef(rFactorParent);
    if (laSize) {
      checkActive(4);
      // Perform a projection of generalized positions and velocities at time t=0
      if(initialProjection) {
        projectGeneralizedPositions(2,true);
        projectGeneralizedVelocities(2);
      }
     for(size_t i=0; i<linkSetValuedActive.size(); i++) {
       if(dynamic_cast<InitialCondition*>(linkSetValuedActive[i]))
	 static_cast<InitialCondition*>(linkSetValuedActive[i])->deactivate();
     }
    }
    checkActive(5); // final update von gActive, ...
    calclaSize(3); // IH
    calcrFactorSize(3); // IH
    updateWRef(WParent[0]);
    updateJrlaRef(JrlaParent[0], 0);
    updateVRef(VParent[0]);
    updatelaRef(laParent);
    updatewbRef(wbParent);
    updaterFactorRef(rFactorParent);
    updateWRef(WParent[1], 1);
    updateJrlaRef(JrlaParent[1], 1);
    updateVRef(VParent[1], 1);
    if(determineEquilibriumState) {
      Residuum f(this);
      MultiDimNewtonMethod newton(&f);
      newton.setMaximumNumberOfIterations(ds->getMaxIter());
      newton.setTolerance(getDynamicSystemSolverTolerance());
      newton.setLinearAlgebra(1);
      z = newton.solve(z);
      if(newton.getNumberOfIterations() > ds->getHighIter())
        msg(Warn) << "high number of iterations in DynamicSystemSolver::computeInitialCondition: " << newton.getNumberOfIterations() << endl;
      if(newton.getInfo() != 0)
        throwError("(DynamicSystemSolver::computeInitialCondition): computation of equilibrium state failed!");
    }
  }

  int DynamicSystemSolver::solveConstraintsLinearEquations() {
    la = slvLS(evalG(), -evalbc()); // slvLS because of undetermined system of equations
    return 1;
  }

  Vec ConstraintResiduum::operator()(const Vec &la) {
    // H(la,alpha) = W^T * M^-1 * ( V * la + alpha * r(la) ) + bc

    dss->setla(la);
    auto &r = dss->getr(0, false);

    // linear part
    auto rLin = dss->evalV() * la;

    // nonlinear part
    r.init(0.0);
    dss->Group::updater(); // adds all terms being nonlinear in la to r[0]
    auto rNonlin = r;

    // homotopy function with alpha
    r = rLin + alpha * rNonlin;
    return dss->evalW().T() * slvLLFac(dss->evalLLM(), r) + dss->evalbc();
  } 

  SqrMat ConstraintJacobian::operator()(const Vec &la) {
    // H(la,alpha) = W^T * M^-1 * ( V * la + alpha * r(la) ) + bc
    // dHdla(la, alpha) = W^T * M^-1 * ( V + alpha * Jrla(la) )

    dss->setla(la);
    auto &Jrla = dss->getJrla(0, false);

    // linear part
    auto JrlaLin = dss->evalV();

    // nonlinear part
    Jrla.init(0.0);
    dss->Group::updateJrla(); // adds all terms being nonlinear in la to Jrla[0]
    auto JrlaNonlin = Jrla;

    // homotopy function with alpha
    Jrla = JrlaLin + alpha * JrlaNonlin;
    return static_cast<SqrMat>(   dss->evalW().T() * slvLLFac(dss->evalLLM(), Jrla)   );
  } 

  int DynamicSystemSolver::solveConstraintsNonlinearEquations() {
    // The non-linear system is defined by the residuum
    // 0 = W^T * M^-1 * ( V * la + r(la) ) + bc
    // where r(la) is just an optional additional non-linear part on top of the linear part V * la
    //
    // We solve this nonlinear equation with a newton root-finding-solver of the homotopy function of the above equation.
    // The simple function is the linear part
    // s(la) = W^T * M^-1 * V * la + bc
    // and the complex function the full function
    // c(la) = W^T * M^-1 * ( V * la + r(la) ) + bc
    // The homotopy function is hence defined by
    // H(la,alpha) = (1-alpha) * s(la) + alpha * c(la) = W^T * M^-1 * V * la + bc + alpha * W^T * M^-1 * r(la) = W^T * M^-1 * ( V * la + alpha * r(la) ) + bc
    // which is the linear equation superposed by the nonlinear-part scaled with the homotopy-parameter alpha
    //
    // We homotopy-parameter alpha is changed in an aggressive matter regarding performance:
    // - alpha is set to 1 after every successful newton-solver
    // - alpha is reduced if the newton-solver has diverge
    // This is possible and feasible since most of the time a solution is found by solving with alpha=0 and then with alpha=1.

    // calculate the initial value for la (alpha=0) = the solution of the linear system
    solveConstraintsLinearEquations();

    // homotopy iteration
    // START: THIS HOMOTOPY ITERATION IS TESTED EXPLICITLY in the test homotopysolver.cc (LCOV_EXCL_START)
    const double dalphaMin = 0.05;
    const int homotopyIterMax = 20;
    int homotopyIter = 0;
    int iter;
    double alphaLastSuccess = 0;
    double alpha = 1;
    while(true) {
      constraintResiduum->setHomotopyParameter(alpha);
      constraintJacobian->setHomotopyParameter(alpha);
      if(alpha != 1)
        msg(Info) << "Intermediate homotopy-parameter "<<alpha<<" needed in DynamicSystemSolver::solveConstraintsNonlinearEquations for convergence."<<endl;
      la = nonlinearConstraintNewtonSolver->solve(la);
      iter = nonlinearConstraintNewtonSolver->getNumberOfIterations();
      if(iter > ds->getHighIter())
        msg(Warn) << "High number of newton-solver-iterations in DynamicSystemSolver::solveConstraintsNonlinearEquations (alpha="+to_string(alpha)+"): " << iter << endl;

      // solution found -> break
      if(nonlinearConstraintNewtonSolver->getInfo() == 0 && alpha == 1)
        break;
      // diverge -> decrease alpha
      if(nonlinearConstraintNewtonSolver->getInfo() == -2 || nonlinearConstraintNewtonSolver->getInfo() == -3) {
        if(alpha-alphaLastSuccess < dalphaMin)
          throwError("Homotopy parameter change to small in DynamicSystemSolver::solveConstraintsNonlinearEquations (alpha="+to_string(alpha)+" alphaLastSuccess="+to_string(alphaLastSuccess)+").");
        alpha = (alphaLastSuccess + alpha)/2;
      }
      // simplified solution found -> increase alpha to 1
      else if(nonlinearConstraintNewtonSolver->getInfo() == 0) {
        alphaLastSuccess = alpha;
        alpha = 1;
      }
      else
        throwError("Newton-solver failure in DynamicSystemSolver::solveConstraintsNonlinearEquations (alpha="+to_string(alpha)+" info="+to_string(nonlinearConstraintNewtonSolver->getInfo())+").");

      homotopyIter++;
      if(homotopyIter > homotopyIterMax)
        throwError("To many homotopy iterations in DynamicSystemSolver::solveConstraintsNonlinearEquations (homotopyIter="+to_string(homotopyIter)+").");
    }
    // END: THIS HOMOTOPY ITERATION IS TESTED EXPLICITLY in the test homotopysolver.cc (LCOV_EXCL_STOP)

    return iter;
  }

  int DynamicSystemSolver::solveImpactsLinearEquations() {
    La = slvLS(evalG(), -evalbi());
    return 1;
  }

  int DynamicSystemSolver::solveImpactsNonlinearEquations() {
    throw runtime_error("impact solver of type nonlinear equation is not implemented!");
  }

  void DynamicSystemSolver::updateG() {
    G <<= evalW().T() * slvLLFac(evalLLM(), evalV());

    if (checkGSize) {
      int k = G.nonZeroElements();
      if(G.size() != Gs.cols() or k != Gs.nonZeroElements())
        Gs.resize(G.size(),G.size(),k,NONINIT);
    }
    else if (Gs.cols() != G.size()) {
      if (G.size() > limitGSize && fabs(facSizeGs - 1) < epsroot)
        facSizeGs = double(G.nonZeroElements()) / double(G.size() * G.size()) * 1.5;
      Gs.resize(G.size(), G.size(), int(G.size() * G.size() * facSizeGs));
    }
    Gs = G;

    updG = false;
  }

  void DynamicSystemSolver::updatebc() {
    bc <<= evalW().T() * slvLLFac(evalLLM(), evalh()) + evalwb();
    updbc = false;
  }

  void DynamicSystemSolver::updatebi() {
    bi <<= evalgd(); // bi = gd + trans(W)*slvLLFac(LLM,h)*dt with dt=0
    updbi = false;
  }

  void DynamicSystemSolver::updatela() {
    if (la.size()) {

      decltype(solveSmooth_) solver_;
      if(useSmoothSolver)
        solver_ = solveSmooth_;
      else
        solver_ = solveConstraints_;

      if(solver_ == &DynamicSystemSolver::solveConstraintsLinearEquations) {
        // none iterative solver -> no restoring and saving of la needed
        iterc = (this->*solver_)();
      }
      else {
        // iterative solver -> restoring and saving of la needed
        if (useOldla)
          initla();
        else
          la.init(0);

        iterc = (this->*solver_)(); // solver election
        if (iterc >= maxIter) {
          msg(Warn) << "Iterations: " << iterc << endl;
          msg(Warn) << "Error: no convergence in constraint solver (t=" << t << ")." << endl;
          if (stopIfNoConvergence) {
            if (dropContactInfo)
              dropContactMatrices();
            throwError("Maximum number of iterations reached in constraint solver");
          }
          msg(Warn) << "Anyway, continuing integration..." << endl;
        }

        if (iterc > highIter)
          msg(Warn) << "high number of iterations in constraint solver: " << iterc << endl;

        if (useOldla)
          savela();
      }
    }

    updla = false;
  }

  void DynamicSystemSolver::updateLa() {
    if (La.size()) {

      if (useOldla)
        initLa();
      else
        La.init(0);

      iteri = (this->*solveImpacts_)(); // solver election
      if (iteri >= maxIter) {
        msg(Warn) << "Iterations: " << iteri << endl;
        msg(Warn) << "Error: no convergence in impact solver (t=" << t << ")." << endl;
        if (stopIfNoConvergence) {
          if (dropContactInfo)
            dropContactMatrices();
          throwError("Maximal Number of iterations reached in impact solver");
        }
        msg(Warn) << "Anyway, continuing integration..." << endl;
      }

      if (iteri > highIter)
        msg(Warn) << "high number of iterations in impact solver: " << iteri << endl;

      if (useOldla)
        saveLa();
    }

    updLa = false;
  }

  void DynamicSystemSolver::decreaserFactors() {

    for (vector<Link*>::iterator i = linkSetValuedActive.begin(); i != linkSetValuedActive.end(); ++i)
      (*i)->decreaserFactors();
  }

  void DynamicSystemSolver::getLinkStatus(VecInt &LinkStatusExt) {
    if (LinkStatusExt.size() < LinkStatusSize)
      LinkStatusExt.resize(LinkStatusSize);
    if (LinkStatus() != LinkStatusExt())
      updateLinkStatusRef(LinkStatusExt);
    updateLinkStatus();
  }

  void DynamicSystemSolver::getLinkStatusReg(VecInt &LinkStatusRegExt) {
    if (LinkStatusRegExt.size() < LinkStatusRegSize)
      LinkStatusRegExt.resize(LinkStatusRegSize);
    if (LinkStatusReg() != LinkStatusRegExt())
      updateLinkStatusRegRef(LinkStatusRegExt);
    updateLinkStatusReg();
  }

  bool DynamicSystemSolver::positionDriftCompensationNeeded(double gmax) {
    // update g to represent only closed contacts
    calcgSize(1);
    updategRef(gParent);
    // get g of closed contacts
    const fmatvec::Vec &g=evalg();
    // check maximal drift
    for(int i=0; i<g.size(); ++i)
      if(abs(g(i))>gmax)
        return true;
    return false;
  }

  bool DynamicSystemSolver::velocityDriftCompensationNeeded(double gdmax) {
    // update gd to represent only closed contacts in stick mode
    calcgdSize(3);
    updategdRef(gdParent);
    // get gd of closed contacts in stick mode
    const fmatvec::Vec &gd=evalgd();
    // check maximal drift
    for(int i=0; i<gd.size(); ++i)
      if(abs(gd(i))>gdmax)
        return true;
    return false;
  }

  void DynamicSystemSolver::projectGeneralizedPositions(int mode, bool fullUpdate) {
    DynamicSystemSolver::throwIfExitRequested();
    msg(Info) << "System projection of generalized position at t = " << getTime() << " (mode=" << mode << " fullUpdate=" << fullUpdate << ")." << endl;

    int gID = 0;
    int laID = 0;
    int corrID = 0;
    if (mode == 3) { // impact
      gID = 1; // IG
      laID = 4;
      corrID = 1;
    }
    else if (mode == 2) { // opening, slip->stick
      gID = 2; // IB
      laID = 5;
      corrID = 2;
    }
    else if (mode == 1) { // opening
      gID = 2; // IB
      laID = 5;
      corrID = 2;
    }
    else
      throwError("Internal error");

    calcgSize(gID);
    calccorrSize(corrID);
    updatecorrRef(corrParent);
    updategRef(gParent);
    updg = true;
    updatecorr(corrID);
    Vec nu(getuSize());
    calclaSize(laID);
    updateWRef(WParent[0]);
    updW[0] = true;
    SqrMat Gv = SqrMat(evalW().T() * slvLLFac(evalLLM(), evalW()));
    DynamicSystemSolver::throwIfExitRequested();
    Mat T = evalT();
    int iter = 0;
    bool highIterMsgPrinted=false;
    while (nrmInf(evalg() - corr) >= tolProj) {
      DynamicSystemSolver::throwIfExitRequested();
      if (++iter >= maxIter) {
        msg(Warn) << "Iterations: " << iter << endl;
        msg(Warn) << "Error: no convergence in projection of generalized positions (t=" << t << ")." << endl;
        if(stopIfNoConvergence)
          throwError("Maximal Number of iterations reached in projection of generalized position");
        msg(Warn) << "Anyway, continuing integration..." << endl;
        break;
      }
      if (iter > highIter && !highIterMsgPrinted) {
        msg(Warn) << "high number of iterations in projection of generalized positions: " << iter << endl;// print only ones
        highIterMsgPrinted=true;
      }
      if(fullUpdate) Gv = SqrMat(evalW().T() * slvLLFac(evalLLM(), evalW()));
      Vec mu = slvLS(Gv, -evalg() + getW(0,false).T() * nu + corr);
      Vec dnu = slvLLFac(getLLM(false), getW(0,false) * mu) - nu;
      nu += dnu;
      q += T * dnu;
      resetUpToDate();
    }
    calclaSize(3);
    updateWRef(WParent[0]);
    calcgSize(0);
    updategRef(gParent);
  }

  void DynamicSystemSolver::projectGeneralizedVelocities(int mode) {
    DynamicSystemSolver::throwIfExitRequested();
    msg(Info) << "System projection of generalized velocities at t = " << getTime() << " (mode=" << mode << ")." << endl;

    int gdID = 0; // IH
    int corrID = 0;
    if (mode == 3) { // impact
      gdID = 3; // IH
      corrID = 4; // IH
    }
    else if (mode == 2) { // opening, slip->stick
      gdID = 3;
      corrID = 4; // IH
    }
    else if (mode == 1) { // opening and stick->slip
      gdID = 3;
      corrID = 4; // IH
    }
    else
      throwError("Internal error");
    calccorrSize(corrID); // IH
    if (corrSize) {
      calcgdSize(gdID); // IH
      updatecorrRef(corrParent);
      updategdRef(gdParent);
      updgd = true;
      updatecorr(corrID);

      calclaSize(gdID);
      updateWRef(WParent[0]);
      updW[0] = true;

      if (laSize) {
        SqrMat Gv = SqrMat(evalW().T() * slvLLFac(evalLLM(), evalW()));
        Vec mu = slvLS(Gv, -evalgd() + corr);
        DynamicSystemSolver::throwIfExitRequested();

        // test for inconsistent links (in this case the above slvLS finds a solution mu for which the test shows a none zero residuum -> this is a modelling error of links)
        auto res = Gv * mu - (-evalgd() + corr);
        if(nrmInf(res) > 1e-10)
          throwError("The projection of generalized velocities failed with a residuum of "+to_string(nrmInf(res))+". Check your model for inconsistent links.");

        u += slvLLFac(getLLM(), getW() * mu);
        resetUpToDate();
        DynamicSystemSolver::throwIfExitRequested();
      }
    }
  }

  void DynamicSystemSolver::savela() {
    for (vector<Link*>::iterator i = linkSetValued.begin(); i != linkSetValued.end(); ++i)
      (**i).savela();
  }

  void DynamicSystemSolver::initla() {
    for (vector<Link*>::iterator i = linkSetValued.begin(); i != linkSetValued.end(); ++i)
      (**i).initla();
  }

  void DynamicSystemSolver::saveLa() {
    for (vector<Link*>::iterator i = linkSetValued.begin(); i != linkSetValued.end(); ++i)
      (**i).saveLa();
  }

  void DynamicSystemSolver::initLa() {
    for (vector<Link*>::iterator i = linkSetValued.begin(); i != linkSetValued.end(); ++i)
      (**i).initLa();
  }

  void DynamicSystemSolver::addElement(Element *element_) {
    Object* object_ = dynamic_cast<Object*>(element_);
    Link* link_ = dynamic_cast<Link*>(element_);
    if (object_)
      addObject(object_);
    else if (link_)
      addLink(link_);
    else {
      throwError("(DynamicSystemSolver: addElement()): No such type of Element to add!");
    }
  }

  Element* DynamicSystemSolver::getElement(const string &name) {
    //   unsigned int i1;
    //   for(i1=0; i1<object.size(); i1++) {
    //     if(object[i1]->getName() == name) return (Element*)object[i1];
    //   }
    //   for(i1=0; i1<object.size(); i1++) {
    //     if(object[i1]->getPath() == name) return (Element*)object[i1];
    //   }
    //   unsigned int i2;
    //   for(i2=0; i2<link.size(); i2++) {
    //     if(link[i2]->getName() == name) return (Element*)link[i2];
    //   }
    //   for(i2=0; i2<link.size(); i2++) {
    //     if(link[i2]->getPath() == name) return (Element*)link[i2];
    //   }
    //   unsigned int i3;
    //   for(i3=0; i3<extraDynamic.size(); i3++) {
    //     if(extraDynamic[i3]->getName() == name) return (Element*)extraDynamic[i3];
    //   }
    //   for(i3=0; i3<extraDynamic.size(); i3++) {
    //     if(extraDynamic[i3]->getPath() == name) return (Element*)extraDynamic[i3];
    //   }
    //   if(!(i1<object.size())||!(i2<link.size())||!(i3<extraDynamic.size())) msg(Error) << "Error: The DynamicSystemSolver " << this->name <<" comprises no element " << name << "!" << endl; 
    //   assert(i1<object.size()||i2<link.size()||!(i3<extraDynamic.size()));
    return NULL;
  }

  string DynamicSystemSolver::getSolverInfo() {
    stringstream info;

    if (impactSolver == GaussSeidel)
      info << "GaussSeidel";
    else if (impactSolver == direct)
      info << "direct";
    else if (impactSolver == directNonlinear)
      info << "directNonlinear";
    else if (impactSolver == fixedpoint)
      info << "fixedpoint";
    else if (impactSolver == rootfinding)
      info << "rootfinding";

    return info.str();
  }

  void DynamicSystemSolver::dropContactMatrices() {
    msg(Info) << "dropping contact matrices to file <dump_matrices.asc>" << endl;
    ofstream contactDrop("dump_matrices.asc");

    contactDrop << "constraint functions g" << endl << evalg() << endl << endl;
    contactDrop << endl;
    contactDrop << "mass matrix M" << endl << evalM() << endl << endl;
    contactDrop << "generalized force vector h" << endl << evalh() << endl << endl;
    contactDrop << "generalized force directions W" << endl << evalW() << endl << endl;
    contactDrop << "generalized force directions V" << endl << evalV() << endl << endl;
    contactDrop << "mass action matrix G" << endl << evalG() << endl << endl;
    contactDrop << "vector wb" << endl << evalwb() << endl << endl;
    contactDrop << endl;
    contactDrop << "constraint velocities gp" << endl << evalgd() << endl << endl;
    contactDrop << "non-holonomic part in gp; bc" << endl << bc << endl << endl;
    contactDrop << "non-holonomic part in gp; bi" << endl << bi << endl << endl;
    contactDrop << "Lagrange multipliers la" << endl << la << endl << endl;
    contactDrop << "Lagrange multipliers La" << endl << La << endl << endl;
    contactDrop.close();
  }

  DynamicSystemSolver::SignalHandler::SignalHandler() {
    exitRequest = false;
    silentExit = false;
    #ifndef _WIN32
    oldSigHup=signal(SIGHUP, sigInterruptHandler);
    #endif
    oldSigInt=signal(SIGINT, sigInterruptHandler);
    oldSigTerm=signal(SIGTERM, sigInterruptHandler);
  }

  DynamicSystemSolver::SignalHandler::~SignalHandler() {
    #ifndef _WIN32
    signal(SIGHUP, oldSigHup);
    #endif
    signal(SIGINT, oldSigInt);
    signal(SIGTERM, oldSigTerm);
  }

  void DynamicSystemSolver::sigInterruptHandler(int) {
    exitRequest = true;
  }

  void DynamicSystemSolver::interrupt(bool silent) {
    exitRequest = true;
    silentExit = silent;
  }

  void DynamicSystemSolver::writez(string fileName, bool formatH5) {
    if (formatH5) {
      H5::File file(fileName, H5::File::write);

      Group::writez(&file);
    }
    else {
      ofstream file(fileName);
      file.setf(ios::scientific);
      file.precision(numeric_limits<double>::digits10 + 1);
      for (int i = 0; i < q.size(); i++)
        file << q(i) << endl;
      for (int i = 0; i < u.size(); i++)
        file << u(i) << endl;
      for (int i = 0; i < x.size(); i++)
        file << x(i) << endl;
      for (int i = 0; i < curis.size(); i++)
        file << curis(i) << endl;
      file.close();
    }
  }

  void DynamicSystemSolver::writeStateTable(string fileName) {
    if(tabz.empty()) {
      tabz.resize(zSize+isSize);
      updateStateTable();
    }
    ofstream file(fileName);
    for (size_t i = 0; i < tabz.size(); i++)
      file << tabz[i].name << " " << tabz[i].label << " " << tabz[i].number << endl;
    file.close();
  }

  void DynamicSystemSolver::readz0(string fileName) {
    H5::File file(fileName, H5::File::read);

    DynamicSystem::readz0(&file);

    READZ0 = true;
  }

  void DynamicSystemSolver::updatezRef(Vec &zParent) {
    z.ref(zParent, RangeV(0, getzSize()-1));

    q.ref(z, RangeV(0, qSize - 1));
    u.ref(z, RangeV(qSize, qSize + uSize[0] - 1));
    x.ref(z, RangeV(qSize + uSize[0], qSize + uSize[0] + xSize - 1));

    updateqRef(q);
    updateuRef(u);
    updatexRef(x);
  }

  void DynamicSystemSolver::updatezdRef(Vec &zdParent) {
    zd.ref(zdParent, RangeV(0, getzSize()-1));

    qd.ref(zd, RangeV(0, qSize - 1));
    ud.ref(zd, RangeV(qSize, qSize + uSize[0] - 1));
    xd.ref(zd, RangeV(qSize + uSize[0], qSize + uSize[0] + xSize - 1));

    updateqdRef(qd);
    updateudRef(ud);
    updatexdRef(xd);

    updateudallRef(ud);
  }

  void DynamicSystemSolver::constructor() {
    plotFeature[plotRecursive] = true;
    plotFeatureForChildren[plotRecursive] = true;
    plotFeature[openMBV] = true;
    plotFeatureForChildren[openMBV] = true;
  }

  void DynamicSystemSolver::initializeUsingXML(DOMElement *element) {
    Group::initializeUsingXML(element);
    DOMElement *e;
    // search first Environment element
    e = E(element)->getFirstElementChildNamed(MBSIM%"environments")->getFirstElementChild();

    while (e) {
      addEnvironment(ObjectFactory::createAndInit<Environment>(e));
      e = e->getNextElementSibling();
    }

    e = E(element)->getFirstElementChildNamed(MBSIM%"smoothSolver");
    if (e) {
      std::string str=X()%E(e)->getFirstTextChild()->getData();
      str=str.substr(1,str.length()-2);
      if(str=="fixedpoint") smoothSolver=fixedpoint;
      else if(str=="GaussSeidel") smoothSolver=GaussSeidel;
      else if(str=="direct") smoothSolver=direct;
      else if(str=="directNonlinear") smoothSolver=directNonlinear;
      else if(str=="rootfinding") smoothSolver=rootfinding;
      else smoothSolver=unknownSolver;
    }
    e = E(element)->getFirstElementChildNamed(MBSIM%"constraintSolver");
    if (e) {
      std::string str=X()%E(e)->getFirstTextChild()->getData();
      str=str.substr(1,str.length()-2);
      if(str=="fixedpoint") contactSolver=fixedpoint;
      else if(str=="GaussSeidel") contactSolver=GaussSeidel;
      else if(str=="direct") contactSolver=direct;
      else if(str=="directNonlinear") contactSolver=directNonlinear;
      else if(str=="rootfinding") contactSolver=rootfinding;
      else contactSolver=unknownSolver;
    }
    e = E(element)->getFirstElementChildNamed(MBSIM%"impactSolver");
    if (e) {
      std::string str=X()%E(e)->getFirstTextChild()->getData();
      str=str.substr(1,str.length()-2);
      if(str=="fixedpoint") impactSolver=fixedpoint;
      else if(str=="GaussSeidel") impactSolver=GaussSeidel;
      else if(str=="direct") impactSolver=direct;
      else if(str=="directNonlinear") impactSolver=directNonlinear;
      else if(str=="rootfinding") impactSolver=rootfinding;
      else impactSolver=unknownSolver;
    }
    e = E(element)->getFirstElementChildNamed(MBSIM%"maximumNumberOfIterations");
    if (e)
      setMaximumNumberOfIterations(E(e)->getText<int>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"highNumberOfIterations");
    if (e)
      setHighNumberOfIterations(E(e)->getText<int>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"numericalJacobian");
    if (e)
      setNumericalJacobian(E(e)->getText<bool>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"stopIfNoConvergence");
    if (e)
      setStopIfNoConvergence(E(e)->getText<bool>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"projectionTolerance");
    if (e)
      setProjectionTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"localSolverTolerance");
    if (e)
      setLocalSolverTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"dynamicSystemSolverTolerance");
    if (e)
      setDynamicSystemSolverTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedRelativePositionTolerance");
    if (e)
      setGeneralizedRelativePositionTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedRelativeVelocityTolerance");
    if (e)
      setGeneralizedRelativeVelocityTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedRelativeAccelerationTolerance");
    if (e)
      setGeneralizedRelativeAccelerationTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedForceTolerance");
    if (e)
      setGeneralizedForceTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedImpulseTolerance");
    if (e)
      setGeneralizedImpulseTolerance(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedRelativePositionCorrectionValue");
    if (e)
      setGeneralizedRelativePositionCorrectionValue(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"generalizedRelativeVelocityCorrectionValue");
    if (e)
      setGeneralizedRelativeVelocityCorrectionValue(E(e)->getText<double>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"inverseKinetics");
    if (e)
      setInverseKinetics(E(e)->getText<bool>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"initialProjection");
    if (e)
      setInitialProjection(E(e)->getText<bool>());
    e=E(element)->getFirstElementChildNamed(MBSIM%"determineEquilibriumState");
    if (e)
      setDetermineEquilibriumState(E(e)->getText<bool>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"useConstraintSolverForSmoothMotion");
    if (e && E(e)->getText<bool>()==false)
      Deprecated::message(this, "The use of useConstraintSolverForSmoothMotion with a value of false is deprecated. Remove it, since this is the only supported mode now.", e);
    if (e && E(e)->getText<bool>()==true)
      throwError("The use of useConstraintSolverForSmoothMotion is deprecated and a value of true is no longer supported! Use smoothSolver to adapt the solver for smooth motion.");
    e = E(element)->getFirstElementChildNamed(MBSIM%"useConstraintSolverForPlot");
    if (e)
      setUseConstraintSolverForPlot(E(e)->getText<bool>());

    e = E(element)->getFirstElementChildNamed(MBSIM%"compressionLevel");
    if(e) setCompressionLevel(E(e)->getText<int>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"chunkSize");
    if(e) setChunkSize(E(e)->getText<int>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"cacheSize");
    if(e) setCacheSize(E(e)->getText<int>());
    e = E(element)->getFirstElementChildNamed(MBSIM%"embedOmbvxInH5");
    if(e) setEmbedOmbvxInH5(E(e)->getText<bool>());
  }

  void DynamicSystemSolver::addToGraph(Graph* graph, SqrMat &A, int i, vector<Element*>& eleList) {
    Object *obj = dynamic_cast<Object*>(eleList[i]);
    if(obj) {
      eleList[i]->setName("Object_graph_"+to_string(i)); // just a unique local name
      graph->addObject(eleList[i]->computeLevel(), obj);
    }
    A(i, i) = -1;

    for (int j = 0; j < A.cols(); j++)
      if (A(i, j) > 0 && fabs(A(j, j) + 1) > epsroot) // child node of object i
        addToGraph(graph, A, j, eleList);
  }

  const Vec& DynamicSystemSolver::shift(std::optional<std::reference_wrapper<bool>> &&velProjWasCalled,
                                        std::optional<std::reference_wrapper<bool>> &&posProjWasCalled) {
    msg(Info) << "System shift at t = " << t << " (rootID=" << rootID << ")." << endl;
    if(posProjWasCalled) posProjWasCalled->get()=false;
    if(velProjWasCalled) velProjWasCalled->get()=false;

    useSmoothSolver = false;

    if (rootID == 3) { // impact (velocity jump)
      bool saveUseOldLa = useOldla;
      useOldla = false;

      checkActive(6); // decide which contacts have closed
      //msg(Info) << "stoss" << endl;

      calcgdSize(3); // IG
      updategdRef(gdParent);
      calclaSize(3); // IG
      calcrFactorSize(3); // IG
      updateJrlaRef(JrlaParent[0]);
      updateWRef(WParent[0]);
      updateVRef(VParent[0]);
      updatelaRef(laParent);
      updateLaRef(LaParent);
      updaterFactorRef(rFactorParent);

      V[0] = evalW(); //updateV() not allowed here
      updV[0] = false;

      u += evaldu();
      checkActive(3); // neuer Zustand nach Stoss
      resetUpToDate();
      // Projektion:
      // - es müssen immer alle Größen projiziert werden
      // - neuer Zustand ab hier bekannt
      // - Auswertung vor Setzen von gActive und gdActive
      projectGeneralizedPositions(3);
      if(posProjWasCalled) posProjWasCalled->get()=true;
      // Projektion der Geschwindikgeiten erst am Schluss
      //projectGeneralizedVelocities(3);

      if (laSize) {
        calclaSize(3); // IH
        calcrFactorSize(3); // IH
        updateJrlaRef(JrlaParent[0]);
        updateWRef(WParent[0]);
        updateVRef(VParent[0]);
        updatelaRef(laParent);
        updatewbRef(wbParent);
        updaterFactorRef(rFactorParent);

        checkActive(4);
        projectGeneralizedPositions(2);
        if(posProjWasCalled) posProjWasCalled->get()=true;
        projectGeneralizedVelocities(2);
        if(velProjWasCalled) velProjWasCalled->get()=true;
      }
      useOldla = saveUseOldLa;
    }
    else if (rootID == 2) { // transition from slip to stick (acceleration jump)
      //msg(Info) << "haften" << endl;
      checkActive(7); // decide which contacts may stick

      calclaSize(3); // IH
      calcrFactorSize(3); // IH
      updateJrlaRef(JrlaParent[0]);
      updateWRef(WParent[0]);
      updateVRef(VParent[0]);
      updatelaRef(laParent);
      updatewbRef(wbParent);
      updaterFactorRef(rFactorParent);

      if (laSize) {
        checkActive(4);

        projectGeneralizedPositions(2);
        if(posProjWasCalled) posProjWasCalled->get()=true;
        projectGeneralizedVelocities(2);
        if(velProjWasCalled) velProjWasCalled->get()=true;
      }
    }
    else if (rootID == 1) { // contact opens or transition from stick to slip
      checkActive(8);

      projectGeneralizedPositions(1);
      if(posProjWasCalled) posProjWasCalled->get()=true;
      projectGeneralizedVelocities(1);
      if(velProjWasCalled) velProjWasCalled->get()=true;
    }

    if(rootID >= 0) {
      checkActive(5); // final update von gActive, ...
      calclaSize(3); // IH
      calcrFactorSize(3); // IH
      updateJrlaRef(JrlaParent[0]);
      updateWRef(WParent[0]);
      updateVRef(VParent[0]);
      updatelaRef(laParent);
      updatewbRef(wbParent);
      updaterFactorRef(rFactorParent);
    }

    return zParent;
  }

  void DynamicSystemSolver::updatelaInverseKinetics() {
    updateJrlaRef(JrlaParent[1], 1);
    updateWRef(WParent[1], 1);
    updateVRef(VParent[1], 1);
    int n = evalWInverseKinetics().cols();
    int m1 = WInverseKinetics.rows();
    int m2 = evalbInverseKinetics().rows();
    Mat A(m1 + m2, n);
    Vec b(m1 + m2);
    A.set(RangeV(0, m1 - 1), RangeV(0, n - 1), WInverseKinetics);
    A.set(RangeV(m1, m1 + m2 - 1), RangeV(0, n - 1), bInverseKinetics);
    b.set(RangeV(0, m1 - 1), -evalh(1) - evalr(1));
    laInverseKinetics = slvLL(JTJ(A), A.T() * b);
  }

  void DynamicSystemSolver::updatedq() {
    Group::updatedq();
    upddq = false;
  }

  void DynamicSystemSolver::updatedu() {
    Group::updatedu();
    upddu = false;
  }

  void DynamicSystemSolver::updatedx() {
    Group::updatedx();
    upddx = false;
  }

  void DynamicSystemSolver::updateStopVector() {
    Group::updateStopVector();
    updsv = false;
  }

  void DynamicSystemSolver::updateInternalState() {
    throwIfExitRequested(); // updateInternalState is called by all integrators
    aboutToUpdateInternalState();
    curisParent = nextisParent;
  }

  void DynamicSystemSolver::resetUpToDate() {
    updT = true;
    updh[0] = true;
    updh[1] = true;
    updr[0] = true;
    updr[1] = true;
    updJrla[0] = true;
    updJrla[1] = true;
    updrdt = true;
    updM = true;
    updLLM = true;
    updW[0] = true;
    updW[1] = true;
    updV[0] = true;
    updV[1] = true;
    updwb = true;
    updg = true;
    updgd = true;
    updG = true;
    updbc = true;
    updbi = true;
    updsv = true;
    updzd = true;
    updla = true;
    updLa = true;
    upddq = true;
    upddu = true;
    upddx = true;
    Group::resetUpToDate();
  }

  const Vec& DynamicSystemSolver::evalzd() {
    if(updzd) {
      useSmoothSolver = true;
      updatezd();
    }
    return zd;
  }

  void DynamicSystemSolver::plot() {
    throwIfExitRequested(); // plot is called by all solvers
    useSmoothSolver = not(useConstraintSolverForPlot);
    if (inverseKinetics) updatelaInverseKinetics();
    plottingTask = true;
    try {
      Group::plot();
    }
    catch(SilentMBSimError &ex) {
      plottingTask = false;
      msg(Error) << "An silent mbsim-error exception during plot was detected and is converted to a normal mbsim-error exception. The last plot at t=" << getTime() << " may be incomplete." << endl;
      throw MBSimError(ex);
    }
    catch(...) {
      plottingTask = false;
      msg(Error) << "An exception during plot was detected. The last plot at t=" << getTime() << " may be incomplete." << endl;
      throw;
    }
    plottingTask = false;
    if(plottedRows==0) {
      // we enable SWMR after the frist plot to ensure that readers see at least the initial plot step
      if(hdf5File)
        hdf5File->enableSWMR();
      if(openMBVGrp) {
        getOpenMBVGrp()->setRowSize(1);
        openMBVGrp->enableSWMR();
      }
    }
    plottedRows++;
    if(hdf5File)
      hdf5File->flushIfRequested();
    if(openMBVGrp) {
      getOpenMBVGrp()->flushIfRequested([this](auto grp) {
        // if a flush happens then this function is called
        grp->setRowSize(plottedRows);
      });
    }
  }

  void DynamicSystemSolver::postprocessing() {
    if(openMBVGrp) {
      getOpenMBVGrp()->flush();
      openMBVGrp->setRowSize(plottedRows);
    }
    Group::postprocessing();
  }

  const Vec& DynamicSystemSolver::evalsv() {
    if(updsv) {
      useSmoothSolver = false;
      updateStopVector();
    }
    return sv;
  }

  const Vec& DynamicSystemSolver::evalz0() {
    initz();
    return z;
  }

  void DynamicSystemSolver::addEnvironment(Environment* env) {
    // check for duplicates of the same type
    auto &curType=typeid(*env);
    for(auto &e : environments) {
      auto &e_=*e;
      if(curType==typeid(e_))
        throwError("An Environment of type "+boost::core::demangle(curType.name())+" already exists in this DynamicSystemSolver.");
    }
    environments.emplace_back(unique_ptr<Environment>(env));
  }

  MBSimEnvironment* DynamicSystemSolver::getMBSimEnvironment() {
    if(!mbsimEnvironment)
      mbsimEnvironment=getEnvironment<MBSimEnvironment>();
    return mbsimEnvironment;
  }

}
