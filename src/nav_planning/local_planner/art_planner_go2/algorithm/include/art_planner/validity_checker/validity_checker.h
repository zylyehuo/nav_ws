#pragma once

#include "validity_checker_feet.h"
#include "validity_checker_body.h"

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/SE3StateSpace.h>
#include <ompl/base/StateValidityChecker.h>
#include <ompl/base/State.h>

#include "art_planner/map/map.h"



namespace ob = ompl::base;

namespace art_planner {



class StateValidityChecker : public ob::StateValidityChecker {

  ValidityCheckerFeet checker_feet_;
  ValidityCheckerBody checker_body_;

  ParamsConstPtr params_;

public:
   StateValidityChecker(const ob::SpaceInformationPtr &si,
                        const ParamsConstPtr& params);

   void setMap(const std::shared_ptr<Map>& map);

   void updateHeightField();

   bool hasMap() const;

   // Execution monitor only. Native planning still checks both body and feet.
   bool isBodyValid(const ob::State *state) const {
     const auto feet = Pose3FromSE3(state);
     return checker_body_.isValid(feet * Pose3FromXYZ(params_->robot.torso.offset.x,
         params_->robot.torso.offset.y, params_->robot.torso.offset.z - params_->robot.feet.offset.z));
   }

   // Diagnostic only; uses the same body and support checks as isValid.
   const char* invalidReason(const ob::State *state) const;

   virtual bool isValid(const ob::State *state) const override;
};



}
