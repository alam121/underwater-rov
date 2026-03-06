// Copyright 2025 Projection TUV
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DVL_WIDGET_H
#define DVL_WIDGET_H

#include <QWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <mutex>

namespace rviz_aerial_plugins
{

    namespace displays
    {

        class DVLWidget : public QWidget
        {
            Q_OBJECT
        public:
            explicit DVLWidget(QWidget *parent = 0);
            ~DVLWidget();

            /// Set DVL linear velocity (m/s)
            void setVelocity(float vx, float vy, float vz);

            /// Set DVL altitude (m)
            void setAltitude(float altitude);

            /// Set DVL status (uint16 bitmask)
            void setStatus(uint16_t status);

            /// Set dead reckoning position (m)
            void setDRPosition(float x, float y, float z);

            /// Set dead reckoning orientation (degrees)
            void setDROrientation(float roll, float pitch, float yaw);

            /// Update the display
            void updateDisplay();

        private:
            std::mutex mutex_;

            // Velocity labels
            QLabel *vx_label_;
            QLabel *vy_label_;
            QLabel *vz_label_;

            // Altitude label
            QLabel *altitude_label_;

            // Status label
            QLabel *status_label_;

            // Dead reckoning labels
            QLabel *dr_x_label_;
            QLabel *dr_y_label_;
            QLabel *dr_z_label_;
            QLabel *dr_roll_label_;
            QLabel *dr_pitch_label_;
            QLabel *dr_yaw_label_;

            // Data storage
            float vx_, vy_, vz_;
            float altitude_;
            uint16_t status_;
            float dr_x_, dr_y_, dr_z_;
            float dr_roll_, dr_pitch_, dr_yaw_;
        };

    } // namespace displays

} // namespace rviz_aerial_plugins

#endif // DVL_WIDGET_H