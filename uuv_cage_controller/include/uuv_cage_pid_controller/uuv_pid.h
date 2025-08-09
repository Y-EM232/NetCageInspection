#pragma once

#include <ros/ros.h>
#include <iostream>
#include <fstream>
using namespace std;

namespace UUVPID
{
    class UUVPID {
        public:

            UUVPID(double KP, double KI ,double KD, double min_value, double max_value)
                : KP_(KP), KI_(KI), KD_(KD), min_value_(min_value), max_value_(max_value)

            {
                // cout << " KP=" << KP_ << " KI=" << KI_ <<  " KD=" << KD_ <<endl;
            
            }

            double 
            getoutput(double num)
            {
                
                error = num;
                tmoment = ros::Time::now().toSec();
                del_time = tmoment - prev_tmoment;   //当前时刻-上一个时刻 = 间隔时刻
                integral += prev_error * del_time;   //对误差积分，也就是误差的无限和  积分=积分+累计误差
                result = (KP_ * error + KD_ * (error - prev_error) / del_time + KI_ * integral);
                prev_tmoment = tmoment;    //时间的迭代
                if (fabs(result) > max_value_)
                {
                    result = max_value_ * result / fabs(result);
                }
                if (fabs(result) < min_value_)
                {
                    result = 0;
                }

                return result;

            }


        private:

            double KP_,  KI_, KD_;
            double min_value_, max_value_;
            double result;
            double tmoment;
            double prev_error = 0.0;    //前一个误差
            double prev_tmoment = ros::Time::now().toSec();    //当前时间，单位秒s
            double error = 0.0;
            double integral = 0.0;
            double del_time = 0.0;


    };
}

