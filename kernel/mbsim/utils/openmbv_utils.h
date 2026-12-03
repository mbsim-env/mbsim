/* Copyright (C) 2004-2009 MBSim Development Team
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

#ifndef _OPENMBV_UTILS_H_
#define _OPENMBV_UTILS_H_

#include <fmatvec/fmatvec.h>
#include <openmbvcppinterface/objectfactory.h>

namespace OpenMBV {
  class Body;
  class DynamicColoredBody;
  class RigidBody;
  class Arrow;
  class Frame;
  class Cuboid;
  class CoilSpring;
  class IndexedLineSet;
}

namespace MBSim {

  class OpenMBVBody {
    protected:
      std::string id;
      bool sva { false };
    public:
      OpenMBVBody(bool skipInViewAll_) : sva(skipInViewAll_) {};
      void initializeUsingXML(xercesc::DOMElement *element);
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::Body> &object);
  };

  class OpenMBVColoredBody : public OpenMBVBody {
    protected:
      fmatvec::Vec3 dc;
      double tp, ps, lw;
    public:
      OpenMBVColoredBody(const fmatvec::Vec3 &dc_=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp_=0, double ps_=0, double lw_=0, bool sva_=false) : OpenMBVBody(sva_), dc(dc_), tp(tp_), ps(ps_), lw(lw_) { }
      void initializeUsingXML(xercesc::DOMElement *element);
      template<class T>
      std::shared_ptr<T> createOpenMBV() {
        std::shared_ptr<T> object = OpenMBV::ObjectFactory::create<T>();
        initializeObject(object);
        return object;
      }
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::DynamicColoredBody> &object);
  };

  class OpenMBVDynamicColoredBody : public OpenMBVColoredBody {
    protected:
      unsigned int cR;
      double minCol, maxCol;
      std::vector<std::string> cRL;
    public:
      OpenMBVDynamicColoredBody(unsigned cR_=0, double minCol_=0, double maxCol_=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVColoredBody(dc,tp,ps,lw,sva), cR(cR_), minCol(minCol_), maxCol(maxCol_), cRL(1,"none") { }
      void initializeUsingXML(xercesc::DOMElement *element);
      unsigned int getColorRepresentation() const { return cR; }
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::DynamicColoredBody> &object);
  };

  class OpenMBVArrow : public OpenMBVDynamicColoredBody {
    public:
      enum Type {
        line,
        fromHead,
        toHead,
        bothHeads,
        fromDoubleHead,
        toDoubleHead,
        bothDoubleHeads
      };
      enum Components {
        vectorForm,
        componentsInWorld,
        componentsInLocal,
      };
      enum ReferencePoint {
        toPoint,
        fromPoint,
        midPoint
      };
      enum ColorRepresentation {
        none=0,
        absoluteValue
      };
    protected:
      double sL, sS;
      OpenMBVArrow::Type type;
      OpenMBVArrow::Components components;
      OpenMBVArrow::ReferencePoint refPoint;
      bool createLocalFrame;
    public:
      OpenMBVArrow(double sL_=1, double sS_=1, const OpenMBVArrow::Type &type_=OpenMBVArrow::toHead, const OpenMBVArrow::ReferencePoint &refPoint_=OpenMBVArrow::fromPoint, unsigned int cR=0, double minCol=0, double maxCol=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, const OpenMBVArrow::Components &components_=OpenMBVArrow::vectorForm, bool createLocalFrame_=false, bool sva=false);
      void initializeUsingXML(xercesc::DOMElement *element);
      std::shared_ptr<OpenMBV::Arrow> createOpenMBV();
      double getsL() const { return sL; }
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::Arrow> &object);
  };

  class OpenMBVInteractionArrow : public OpenMBVArrow {
    public:
      enum SideOfInteraction {
        action=0,
        reaction,
        both
      };
    protected:
      unsigned int sI;
    public:
      OpenMBVInteractionArrow(unsigned int sI_=0, double sL=1, double sS=1, const OpenMBVArrow::Type &type=OpenMBVArrow::toHead, const OpenMBVArrow::ReferencePoint &refPoint=OpenMBVArrow::fromPoint, unsigned int cR=0, double minCol=0, double maxCol=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, const OpenMBVArrow::Components &components=OpenMBVArrow::vectorForm, bool createLocalFrame_=false, bool sva=false);
      void initializeUsingXML(xercesc::DOMElement *element);
      unsigned int getSideOfInteraction() const { return sI; }
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::Arrow> &object);
  };

  class OpenMBVFrictionArrow : public OpenMBVInteractionArrow {
    public:
      enum ColorRepresentation {
        none=0,
        absoluteValue,
        stickslip
      };
    public:
      OpenMBVFrictionArrow(unsigned int sI=0, double sL=1, double sS=1, const OpenMBVArrow::Type &type=OpenMBVArrow::toHead, const OpenMBVArrow::ReferencePoint &refPoint=OpenMBVArrow::fromPoint, unsigned int cR=0, double minCol=0, double maxCol=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, const OpenMBVArrow::Components &components=OpenMBVArrow::vectorForm, bool createLocalFrame_=false, bool sva=false);
  };

  class OpenMBVRigidBody : public OpenMBVColoredBody {
    protected:
      bool path;
    public:
      OpenMBVRigidBody(bool path_=false, const fmatvec::Vec3 &dc_=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp_=0, double ps_=0, double lw_=0, bool sva=false) :
        OpenMBVColoredBody(dc_, tp_, ps_, lw_, sva), path(path_) { }
      void initializeUsingXML(xercesc::DOMElement *element);
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::RigidBody> &object);
  };

  class OpenMBVFrame : public OpenMBVRigidBody {
    protected:
      double size, offset;
    public:
      OpenMBVFrame(double size_=1, double offset_=1, bool path=false, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVRigidBody(path, dc,tp,ps,lw,sva), size(size_), offset(offset_) { }
      void initializeUsingXML(xercesc::DOMElement *element);
      std::shared_ptr<OpenMBV::Frame> createOpenMBV();
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::Frame> &object);
  };

  class OpenMBVLine : public OpenMBVColoredBody {
    protected:
      double l;
    public:
      OpenMBVLine(double l_=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVColoredBody(dc,tp,ps,lw,sva), l(l_) { }
      void initializeUsingXML(xercesc::DOMElement *element);
      std::shared_ptr<OpenMBV::IndexedLineSet> createOpenMBV();
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::IndexedLineSet> &object);
  };

  class OpenMBVPlane : public OpenMBVColoredBody {
    protected:
      fmatvec::Vec2 l;
    public:
      OpenMBVPlane(const fmatvec::Vec2 &l_=fmatvec::Vec2(fmatvec::INIT,1.), const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVColoredBody(dc,tp,ps,lw,sva), l(l_) { }
      void initializeUsingXML(xercesc::DOMElement *element);
      std::shared_ptr<OpenMBV::Cuboid> createOpenMBV();
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::Cuboid> &object);
  };

  class OpenMBVCoilSpring : public OpenMBVDynamicColoredBody {
    public:
      enum Type {
        tube,
        scaledTube,
        polyline,
        tubeShader,
      };
      enum ColorRepresentation {
        none=0,
        deflection,
        tensileForce,
        compressiveForce,
        absoluteForce
      };
    protected:
      double r, cr, sf, n, l;
      OpenMBVCoilSpring::Type type { tube };
    public:
      OpenMBVCoilSpring(double r_=1, double cr_=-1, double sf_=1, double n_=3, double l_=-1, OpenMBVCoilSpring::Type type_=OpenMBVCoilSpring::tube, unsigned int cR=0, double minCol=0, double maxCol=1, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false);
      void initializeUsingXML(xercesc::DOMElement *element);
      std::shared_ptr<OpenMBV::CoilSpring> createOpenMBV();
    protected:
      void initializeObject(const std::shared_ptr<OpenMBV::CoilSpring> &object);
  };

  class OpenMBVPlanarContour : public OpenMBVColoredBody {
    protected:
      std::vector<double> nodes;
      bool filled;
    public:
      OpenMBVPlanarContour(const std::vector<double> &nodes_=std::vector<double>(), bool filled_=false, const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVColoredBody(dc,tp,ps,lw,sva), nodes(nodes_), filled(filled_) { }
      std::shared_ptr<OpenMBV::RigidBody> createOpenMBV();
      void initializeUsingXML(xercesc::DOMElement *element);
      const std::vector<double>& getNodes() const { return nodes; }
      bool getFilled() const { return filled; }
  };

  class OpenMBVSpatialContour : public OpenMBVColoredBody {
    protected:
      std::vector<double> etaNodes, xiNodes;
    public:
      OpenMBVSpatialContour(const std::vector<double> &etaNodes_=std::vector<double>(), const std::vector<double> &xiNodes_=std::vector<double>(), const fmatvec::Vec3 &dc=fmatvec::Vec3(std::vector<double>{-1,1,1}), double tp=0, double ps=0, double lw=0, bool sva=false) : OpenMBVColoredBody(dc,tp,ps,lw,sva), etaNodes(etaNodes_), xiNodes(xiNodes_) { }
      std::shared_ptr<OpenMBV::RigidBody> createOpenMBV();
      void initializeUsingXML(xercesc::DOMElement *element);
      const std::vector<double>& getEtaNodes() const { return etaNodes; }
      const std::vector<double>& getXiNodes() const { return xiNodes; }
  };

}

#endif
