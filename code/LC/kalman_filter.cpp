#include "kalman_filter.h"

Kalman_Filter::Kalman_Filter()
{

}

Kalman_Filter::~Kalman_Filter()
{

}

void Kalman_Filter::KF_time_update()
{
    Xestimated = F*Xestimated;
    Pestimated = F*Pestimated*(F.transpose()) + Q;
}

void Kalman_Filter::KF_meas_update()
{
    Ppropagate = Pestimated;
    K = Ppropagate*H.transpose()*(H*Ppropagate*H.transpose()+R).inverse();
    Xpropagate = Xestimated;
    Xestimated = Xpropagate + K*(Z - H*Xpropagate);
    MatrixXd I = MatrixXd::Identity(Pestimated.rows(),Pestimated.cols());
    Pestimated = (I - K*H)*Ppropagate;
}
