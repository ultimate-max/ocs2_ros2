/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <ocs2_legged_robot_ros/gait/GaitKeyboardPublisher.h>

#include <ocs2_core/misc/CommandLine.h>
#include <ocs2_core/misc/LoadData.h>

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <std_msgs/msg/string.hpp>

#include <ocs2_legged_robot_ros/gait/ModeSequenceTemplateRos.h>


namespace ocs2::legged_robot {
    GaitKeyboardPublisher::GaitKeyboardPublisher(
        const rclcpp::Node::SharedPtr &node, const std::string &gaitFile,
        const std::string &robotName, bool verbose) {
        RCLCPP_INFO_STREAM(node->get_logger(),
                           robotName + "_mpc_mode_schedule node is setting up ...");
        loadData::loadStdVector(gaitFile, "list", gaitList_, verbose);

        logger_ = node->get_logger();
        modeSequenceTemplatePublisher_ =
                node->create_publisher<ocs2_msgs::msg::ModeSchedule>(
                    robotName + "_mpc_mode_schedule", 1);

        // Joystick / AMP publish the gait name as a string. Convert it here so
        // GaitReceiver (centroidal or ComKino) still only sees ModeSchedule.
        gaitCommandSubscriber_ = node->create_subscription<std_msgs::msg::String>(
            "/" + robotName + "/gait_command", 1,
            std::bind(&GaitKeyboardPublisher::gaitCommandCallback, this, std::placeholders::_1));

        gaitMap_.clear();
        for (const auto &gaitName: gaitList_) {
            gaitMap_.insert(
                {gaitName, loadModeSequenceTemplate(gaitFile, gaitName, verbose)});
        }
        RCLCPP_INFO_STREAM(node->get_logger(),
                           robotName + "_mpc_mode_schedule command node is ready. "
                           "Also listening on /" + robotName + "/gait_command");
    }


    void GaitKeyboardPublisher::getKeyboardCommand() {
        const std::string commadMsg =
                "Enter the desired gait, for the list of available gait enter \"list\"";
        std::cout << commadMsg << ": ";

        auto shouldTerminate = []() { return !rclcpp::ok(); };
        const auto commandLine = stringToWords(getCommandLineString(shouldTerminate));

        if (commandLine.empty()) {
            return;
        }

        if (commandLine.size() > 1) {
            std::cout << "WARNING: The command should be a single word." << std::endl;
            return;
        }

        // lower case transform
        auto gaitCommand = commandLine.front();
        std::transform(gaitCommand.begin(), gaitCommand.end(), gaitCommand.begin(),
                       ::tolower);

        if (gaitCommand == "list") {
            printGaitList(gaitList_);
            return;
        }

        publishGaitCommand(gaitCommand);
    }

    void GaitKeyboardPublisher::gaitCommandCallback(
        const std_msgs::msg::String::ConstSharedPtr &msg) {
        publishGaitCommand(msg->data);
    }

    void GaitKeyboardPublisher::publishGaitCommand(std::string gaitCommand) {
        std::string name = gaitCommand;
        double cycleDuration = -1.0;
        double stanceDuration = -1.0;
        const auto at = gaitCommand.find('@');
        if (at != std::string::npos) {
            name = gaitCommand.substr(0, at);
            std::string durationText = gaitCommand.substr(at + 1);
            const auto colon = durationText.find(':');
            std::string stanceText;
            if (colon != std::string::npos) {
                stanceText = durationText.substr(colon + 1);
                durationText = durationText.substr(0, colon);
            }
            try {
                size_t used = 0;
                cycleDuration = std::stod(durationText, &used);
                if (used != durationText.size() || !(cycleDuration > 0.0)) {
                    RCLCPP_WARN(logger_, "Gait duration in \"%s\" must be a positive number of seconds.",
                                gaitCommand.c_str());
                    return;
                }
                if (!stanceText.empty()) {
                    used = 0;
                    stanceDuration = std::stod(stanceText, &used);
                    if (used != stanceText.size() || !(stanceDuration > 0.0) ||
                        !(stanceDuration < cycleDuration)) {
                        RCLCPP_WARN(logger_, "Stance duration in \"%s\" must be shorter than the cycle.",
                                    gaitCommand.c_str());
                        return;
                    }
                }
            } catch (const std::exception&) {
                RCLCPP_WARN(logger_, "Could not parse gait duration from \"%s\".", gaitCommand.c_str());
                return;
            }
        }
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (name.empty() || name == "list") {
            if (name == "list") {
                printGaitList(gaitList_);
            }
            return;
        }
        try {
            // name@cycle:stance keeps the swing longer than the stance by inserting
            // flight. A symmetric trot cannot: the other diagonal is swinging for
            // exactly as long as this one is in contact, so a short step is also
            // a short swing and the foot is still moving when it should plant.
            if (stanceDuration > 0.0 && stanceDuration < 0.5 * cycleDuration - 1e-3) {
                const double half = 0.5 * cycleDuration;
                ModeSequenceTemplate modeSequenceTemplate(
                    {0.0, stanceDuration, half, half + stanceDuration, cycleDuration},
                    {LF_RH, FLY, RF_LH, FLY});
                modeSequenceTemplatePublisher_->publish(createModeSequenceTemplateMsg(modeSequenceTemplate));
                RCLCPP_INFO(logger_,
                            "Published '%s' cycle %.3f s, stance %.3f s, swing %.3f s",
                            name.c_str(), cycleDuration, stanceDuration, cycleDuration - stanceDuration);
                return;
            }
            ModeSequenceTemplate modeSequenceTemplate = gaitMap_.at(name);
            if (cycleDuration > 0.0) {
                const double nominal = modeSequenceTemplate.switchingTimes.empty()
                                           ? 0.0
                                           : modeSequenceTemplate.switchingTimes.back();
                if (!(nominal > 1e-6)) {
                    RCLCPP_WARN(logger_, "Gait \"%s\" has no positive cycle duration to scale.", name.c_str());
                    return;
                }
                const double scale = cycleDuration / nominal;
                for (auto& t : modeSequenceTemplate.switchingTimes) {
                    t *= scale;
                }
            }
            modeSequenceTemplatePublisher_->publish(
                createModeSequenceTemplateMsg(modeSequenceTemplate));
            if (cycleDuration > 0.0) {
                RCLCPP_INFO(logger_, "Published gait '%s' scaled to %.3f s on mpc_mode_schedule",
                            name.c_str(), cycleDuration);
            } else {
                RCLCPP_INFO(logger_, "Published gait '%s' on mpc_mode_schedule", name.c_str());
            }
        } catch (const std::out_of_range &e) {
            RCLCPP_WARN(logger_, "Gait \"%s\" not found.", name.c_str());
            printGaitList(gaitList_);
        }
    }


    void GaitKeyboardPublisher::printGaitList(
        const std::vector<std::string> &gaitList) {
        std::cout << "List of available gaits:\n";
        size_t itr = 0;
        for (const auto &s: gaitList) {
            std::cout << "[" << itr++ << "]: " << s << "\n";
        }
        std::cout << std::endl;
    }
} // namespace ocs2::legged_robot
// end of namespace ocs2
