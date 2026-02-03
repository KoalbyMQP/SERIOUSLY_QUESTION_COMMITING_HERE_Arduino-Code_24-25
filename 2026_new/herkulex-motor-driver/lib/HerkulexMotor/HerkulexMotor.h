#ifndef HerkulexMotor_h
#define HerkulexMotor_h

#include "Arduino.h"

enum class MotorModel{
    DRS_0201,
    DRS_0601,
    DRS_0602,
};

class HerkulexMotor{
    public:
        HerkulexMotor(int id, MotorModel type);
        void setPos();
        int getPos();
        void queueMove();
    private:
        int _id;
        MotorModel _type;
};

#endif