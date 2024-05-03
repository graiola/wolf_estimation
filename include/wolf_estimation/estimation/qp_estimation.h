#ifndef QP_ESTIMATION_H
#define QP_ESTIMATION_H

/*
 * Copyright (C) 2017 IIT-ADVR
 * Authors: Enrico Mingo Hoffman, Arturo Laurenzi
 * email:  enrico.mingo@iit.it, arturo.laurenzi@iit.it
 * Permission is granted to copy, distribute, and/or modify this program
 * under the terms of the GNU Lesser General Public License, version 2 or any
 * later version published by the Free Software Foundation.
 *
 * A copy of the license can be found at
 * https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details
*/

/* Original authors: Enrico Mingo Hoffman, Arturo Laurenzi
   This is part of the OpenSoT examples
*/

#include <OpenSoT/tasks/floating_base/Contact.h>
#include <OpenSoT/utils/AutoStack.h>
#include <OpenSoT/constraints/GenericConstraint.h>
#include <OpenSoT/tasks/floating_base/IMU.h>

namespace OpenSoT {
    /**
     * @brief The FloatingBaseEstimation class interface to a floating base estimator
     */
    class FloatingBaseEstimation{

        /**
         * @brief The Update enum define the type of update of the model for the estimation classes
         */
    public: enum Update
        {
            None = 0, // NO update is done
            Linear = 1, //ONLY the linear part is updated
            Angular = 2, //ONLY the angular part is updated
            All = 3 //BOTH linear and angular part are updated
        };

    public:
        typedef std::shared_ptr<FloatingBaseEstimation> Ptr;

        FloatingBaseEstimation(XBot::ModelInterface::Ptr model,
                               std::vector<std::string> contact_links,
                               const Eigen::MatrixXd& contact_matrix):
            _model(model),
            _contact_matrix(contact_matrix)
        {
            _Qdot.setZero(6);
            model->getJointVelocity(_qdot);

            if(_contact_matrix.rows()>6)
                throw std::invalid_argument("contact_matrix rows > 6 is invalid");
            if(_contact_matrix.cols() != 6)
                throw std::invalid_argument("contact_matrix cols != 6 is invalid");

            for(unsigned int i = 0; i < contact_links.size(); ++i)
                _contact_links[contact_links[i]] = true;

        }

        ~FloatingBaseEstimation()
        {

        }

        virtual bool update(OpenSoT::FloatingBaseEstimation::Update update =
                OpenSoT::FloatingBaseEstimation::Update::None) = 0;

        virtual void log(XBot::MatLogger2::Ptr logger)
        {

        }


        /**
         * @brief setContactState permits to set the stus of a link between contact and
         * free
         * @param contact_link
         * @param state true if the link is in contact
         * @return false if the contact is not in the contact list
         */
        virtual bool setContactState(const std::string& contact_link, const bool state)
        {
            auto it = _contact_links.find(contact_link);
            if(it != _contact_links.end())
                it->second = state;
            else{
                XBot::Logger::error("contact_link %s is not in contact_link list \n", contact_link.c_str());
                return false;}

            return true;
        }

        const Eigen::VectorXd& getFloatingBaseTwist() const
        {
            return _Qdot;
        }

        void getFloatingBaseTwist(Eigen::VectorXd& Q_dot)
        {
            Q_dot = _Qdot;
        }

    protected:
        XBot::ModelInterface::Ptr _model;
        std::map<std::string,bool> _contact_links;
        Eigen::MatrixXd _contact_matrix;
        Eigen::VectorXd _qdot;
        Eigen::VectorXd _Qdot;

    };
}

namespace wolf_estimation
{
/**
     * @brief The qp_estimation class uses a QP to estimate the floating base pose and velocities from
     * contact information and IMU (optional).
     * The QP solved is a weighted sum of the measurements.
     */
class qp_estimation: public OpenSoT::FloatingBaseEstimation
{
public:
  typedef std::shared_ptr<qp_estimation> Ptr;

  qp_estimation(XBot::ModelInterface::Ptr model,
                std::vector<std::string> contact_links,
                const Eigen::MatrixXd& contact_matrix = Eigen::MatrixXd::Identity(6,6));
  ~qp_estimation();
  bool update(OpenSoT::FloatingBaseEstimation::Update update =
      OpenSoT::FloatingBaseEstimation::Update::None);

  virtual bool setContactState(const std::string& contact_link, const bool state);

  virtual void log(XBot::MatLogger2::Ptr logger);

  OpenSoT::AutoStack::Ptr getStack()
  {
    return _autostack;
  }

  OpenSoT::solvers::iHQP::Ptr getSolver()
  {
    return _solver;
  }

private:
  std::list<OpenSoT::tasks::Aggregated::TaskPtr> _contact_tasks;
  std::map<std::string, unsigned int> _map_tasks;
  OpenSoT::tasks::Aggregated::Ptr _aggregated_tasks;
  OpenSoT::solvers::iHQP::Ptr _solver;
  OpenSoT::constraints::GenericConstraint::Ptr _fb_limits;
  OpenSoT::AutoStack::Ptr _autostack;

};

class kinematic_estimation
{
public:
  typedef std::shared_ptr<kinematic_estimation> Ptr;

  /**
         * @brief kinematic_estimation, at the moment only the pose of the floating base is computed
         * @param model
         * @param anchor_link
         * @param anchor_pose is the pose of the anchor in world frame
         */
  kinematic_estimation(XBot::ModelInterface::Ptr model, const std::string& anchor_link,
                       const Eigen::Affine3d& anchor_pose = Eigen::Affine3d::Identity());


  /**
         * @brief getAnchor
         * @return link which represents the anchor
         */
  const std::string& getAnchor();

  /**
         * @brief setAnchor permits to change the anchor link.
         * @param anchor_link
         * @return true if anchor_link exists
         */
  bool setAnchor(const std::string& anchor_link);

  /**
         * @brief getAnchorPose
         * @return the anchor pose in world frame
         */
  const Eigen::Affine3d& getAnchorPose();
  void getAnchorPose(Eigen::Affine3d& anchor_pose);
  /**
         * @brief setAnchorPose set the pose of the anchor in world frame
         * @param world_T_anchor
         */
  void setAnchorPose(const Eigen::Affine3d& world_T_anchor);

  /**
         * @brief update computes the new pose of the floating base in world considering the actual anchor link
         * @param update_model if false the model is not updated with the new computed floating base pose, otherwise is udpated
         */
  void update(const bool update_model = true);

  /**
         * @brief getFloatingBasePose
         * @return the last updated floating base pose in world frame
         */
  const Eigen::Affine3d& getFloatingBasePose();

  /**
         * @brief getFloatingBaseTwist
         * @return the last updated floating base twist in world frame
         */
  const Eigen::Vector6d& getFloatingBaseTwist();

private:
  /**
         * @brief _anchor_link is a link of the robot which is assumed fixed wrt the world frame.
         */
  std::string _anchor_link;

  std::string _base_link;

  /**
         * @brief _world_T_anchor is the pose of the anchor in world frame
         */
  Eigen::Affine3d _world_T_anchor;

  XBot::ModelInterface::Ptr _model;

  Eigen::Affine3d _old_anchor_T_new_anchor;
  Eigen::Affine3d _world_T_new_anchor;
  Eigen::Affine3d _anchor_T_base_link;

  /**
         * @brief _world_T_base_link pose of base_link in world_frame
         */
  Eigen::Affine3d _world_T_base_link;

};

} // namespace

#endif
