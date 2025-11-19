function thrust_clamped = clamp(thrust,ThrustParam)
%CLAMP 이 함수의 요약 설명 위치
%   자세한 설명 위치
assert(ThrustParam.max_thrust > 0)
assert(ThrustParam.min_thrust > 0)
max_thrust = ThrustParam.max_thrust;
min_thrust = ThrustParam.min_thrust;

thrust_clamped = max(min_thrust,min(max_thrust, thrust));

end