"""Controller-local impedance over the verified official 0x1B torque command.

Not the native MIT packet: that packet did not pass hardware validation on
the connected firmware. This loop is bounded by measured host scheduling.
"""
from protocol import number


def parameters(position_deg, velocity_rpm, feedforward_nm, kp, kd):
    return dict(position_deg=number(position_deg,-1170,1170,'力位目标位置'),
                velocity_rpm=number(velocity_rpm,-390,390,'力位目标速度'),
                feedforward_nm=number(feedforward_nm,-6,6,'力位前馈力矩'),
                kp=number(kp,0,20,'主控力位刚度 Kp'),kd=number(kd,0,2,'主控力位阻尼 Kd'))
