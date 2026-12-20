class Pid {
public:
  struct Gains {
    double kp, ki, kd;
  };
  Pid(Gains gains, double out_min, double out_max);
  void reset();
  double update(double setpoint, double measurement, double dt);
  void set_gains(Gains gains);
};