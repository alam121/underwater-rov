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

#include "rviz_aerial_plugins/displays/flight_info/dvl_widget.hpp"
#include <QFont>
#include <cmath>

namespace rviz_aerial_plugins
{

    namespace displays
    {

        DVLWidget::DVLWidget(QWidget *parent)
            : QWidget(parent),
              vx_(0.0f), vy_(0.0f), vz_(0.0f),
              altitude_(0.0f), status_(0),
              dr_x_(0.0f), dr_y_(0.0f), dr_z_(0.0f),
              dr_roll_(0.0f), dr_pitch_(0.0f), dr_yaw_(0.0f)
        {
            QFont font;
            font.setBold(true);
            font.setPointSize(7); // Smaller font for compactness

            // Create group box for DVL data
            QGroupBox *groupBox = new QGroupBox("DVL");
            groupBox->setFont(font);

            // Create grid layout for the DVL data
            QGridLayout *grid = new QGridLayout;
            grid->setSpacing(1);
            grid->setContentsMargins(2, 2, 2, 2);

            // Left section: Velocity, Altitude, Status
            QLabel *vel_title = new QLabel("Velocity (m/s):");
            vel_title->setFont(font);
            grid->addWidget(vel_title, 0, 0, 1, 2);

            QLabel *vx_text = new QLabel("X:");
            vx_text->setFont(font);
            vx_label_ = new QLabel("0.00");
            vx_label_->setFont(font);
            vx_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(vx_text, 1, 0);
            grid->addWidget(vx_label_, 1, 1);

            QLabel *vy_text = new QLabel("Y:");
            vy_text->setFont(font);
            vy_label_ = new QLabel("0.00");
            vy_label_->setFont(font);
            vy_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(vy_text, 2, 0);
            grid->addWidget(vy_label_, 2, 1);

            QLabel *vz_text = new QLabel("Z:");
            vz_text->setFont(font);
            vz_label_ = new QLabel("0.00");
            vz_label_->setFont(font);
            vz_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(vz_text, 3, 0);
            grid->addWidget(vz_label_, 3, 1);

            QLabel *alt_text = new QLabel("Alt (m):");
            alt_text->setFont(font);
            altitude_label_ = new QLabel("0.00");
            altitude_label_->setFont(font);
            altitude_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(alt_text, 4, 0);
            grid->addWidget(altitude_label_, 4, 1);

            QLabel *status_text = new QLabel("Status:");
            status_text->setFont(font);
            status_label_ = new QLabel("0x0000");
            status_label_->setFont(font);
            status_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(status_text, 5, 0);
            grid->addWidget(status_label_, 5, 1);

            // Right section: Dead reckoning position and orientation
            QLabel *dr_pos_title = new QLabel("DR Pos (m):");
            dr_pos_title->setFont(font);
            grid->addWidget(dr_pos_title, 0, 2, 1, 2);

            QLabel *dr_x_text = new QLabel("X:");
            dr_x_text->setFont(font);
            dr_x_label_ = new QLabel("0.00");
            dr_x_label_->setFont(font);
            dr_x_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_x_text, 1, 2);
            grid->addWidget(dr_x_label_, 1, 3);

            QLabel *dr_y_text = new QLabel("Y:");
            dr_y_text->setFont(font);
            dr_y_label_ = new QLabel("0.00");
            dr_y_label_->setFont(font);
            dr_y_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_y_text, 2, 2);
            grid->addWidget(dr_y_label_, 2, 3);

            QLabel *dr_z_text = new QLabel("Z:");
            dr_z_text->setFont(font);
            dr_z_label_ = new QLabel("0.00");
            dr_z_label_->setFont(font);
            dr_z_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_z_text, 3, 2);
            grid->addWidget(dr_z_label_, 3, 3);

            QLabel *dr_ori_title = new QLabel("DR Ori (°):");
            dr_ori_title->setFont(font);
            grid->addWidget(dr_ori_title, 4, 2, 1, 2);

            QLabel *dr_roll_text = new QLabel("R:");
            dr_roll_text->setFont(font);
            dr_roll_label_ = new QLabel("0.0");
            dr_roll_label_->setFont(font);
            dr_roll_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_roll_text, 5, 2);
            grid->addWidget(dr_roll_label_, 5, 3);

            QLabel *dr_pitch_text = new QLabel("P:");
            dr_pitch_text->setFont(font);
            dr_pitch_label_ = new QLabel("0.0");
            dr_pitch_label_->setFont(font);
            dr_pitch_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_pitch_text, 6, 2);
            grid->addWidget(dr_pitch_label_, 6, 3);

            QLabel *dr_yaw_text = new QLabel("Y:");
            dr_yaw_text->setFont(font);
            dr_yaw_label_ = new QLabel("0.0");
            dr_yaw_label_->setFont(font);
            dr_yaw_label_->setAlignment(Qt::AlignRight);
            grid->addWidget(dr_yaw_text, 7, 2);
            grid->addWidget(dr_yaw_label_, 7, 3);

            groupBox->setLayout(grid);

            // Main layout
            QVBoxLayout *main_layout = new QVBoxLayout;
            main_layout->setSpacing(0);
            main_layout->setContentsMargins(0, 0, 0, 0);
            main_layout->addWidget(groupBox);
            setLayout(main_layout);

            // Set size policy
            setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            setMaximumSize(300, 150); // Reduced height without angular velocity
        }

        DVLWidget::~DVLWidget()
        {
        }

        void DVLWidget::setVelocity(float vx, float vy, float vz)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            vx_ = vx;
            vy_ = vy;
            vz_ = vz;
        }

        void DVLWidget::setAltitude(float altitude)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            altitude_ = altitude;
        }

        void DVLWidget::setStatus(uint16_t status)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            status_ = status;
        }

        void DVLWidget::setDRPosition(float x, float y, float z)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            dr_x_ = x;
            dr_y_ = y;
            dr_z_ = z;
        }

        void DVLWidget::setDROrientation(float roll, float pitch, float yaw)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            dr_roll_ = roll;
            dr_pitch_ = pitch;
            dr_yaw_ = yaw;
        }

        void DVLWidget::updateDisplay()
        {
            std::lock_guard<std::mutex> lock(mutex_);

            // Update velocity labels
            vx_label_->setText(QString::number(vx_, 'f', 2));
            vy_label_->setText(QString::number(vy_, 'f', 2));
            vz_label_->setText(QString::number(vz_, 'f', 2));

            // Update altitude
            altitude_label_->setText(QString::number(altitude_, 'f', 2));

            // Update status (show as hex)
            status_label_->setText(QString("0x%1").arg(status_, 4, 16, QChar('0')).toUpper());

            // Update DR position
            dr_x_label_->setText(QString::number(dr_x_, 'f', 2));
            dr_y_label_->setText(QString::number(dr_y_, 'f', 2));
            dr_z_label_->setText(QString::number(dr_z_, 'f', 2));

            // Update DR orientation
            dr_roll_label_->setText(QString::number(dr_roll_, 'f', 1));
            dr_pitch_label_->setText(QString::number(dr_pitch_, 'f', 1));
            dr_yaw_label_->setText(QString::number(dr_yaw_, 'f', 1));
        }

    } // namespace displays

} // namespace rviz_aerial_plugins