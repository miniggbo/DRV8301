"""独立估算直流电压测量滤波器；不访问硬件、不授予通电资格。"""
import json
import math
from pathlib import Path


def estimate(resistance, capacitance, frequency):
    meter_resistance = 10e6
    series_resistance = 2 * resistance
    gain = meter_resistance / (meter_resistance + series_resistance)
    time_constant = series_resistance * gain * capacitance
    # 任意周期内输入限制在±14V；此式为一阶滤波周期稳态峰峰值上界。
    ripple_bound = 28 * gain * math.tanh(1 / (4 * frequency * time_constant))
    return {
        "resistance_each_ohm": resistance,
        "capacitance_f": capacitance,
        "pwm_hz": frequency,
        "dc_gain": gain,
        "time_constant_s": time_constant,
        "cutoff_hz": 1 / (2 * math.pi * time_constant),
        "periodic_ripple_bound_vpp": ripple_bound,
        "periodic_200ms_average_error_bound_v": ripple_bound / (frequency * 0.2),
        "settle_to_1mv_from_28v_s": time_constant * math.log(28 / 0.001),
        "dc_load_current_bound_a": 14 / (meter_resistance + series_resistance),
    }


def main():
    nominal = estimate(10000, 1e-6, 20000)
    corners = [estimate(r, c, f) for r in (9900, 10100)
               for c in (0.8e-6, 1.2e-6) for f in (18000, 22000)]
    assert 0.019 < nominal["time_constant_s"] < 0.021
    assert max(row["settle_to_1mv_from_28v_s"] for row in corners) < 0.25
    result = {
        "status": "离线候选估算，非仪器误差认证或实测电压",
        "topology": "两相分别经10kΩ到HI/LO，1µF无极性电容跨接HI和LO",
        "assumptions": "输入±14V、周期稳态PWM；1%电阻、20%电容、18至22kHz仅为设计包络，非已测公差",
        "nominal": nominal,
        "corners": corners,
        "limitations": ["不覆盖实际开关尖峰、共模整流、漏电、寄生或控制非周期变化",
                        "200ms平均误差界只适用于周期稳态，不适用于电流渐入",
                        "需独立直流源核对增益、零点及稳定性，不反推实测死区"],
    }
    target = Path(__file__).resolve().parents[1] / "evidence/mesc-dcv-filter-review.json"
    target.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(target), "nominal": nominal}, ensure_ascii=False))


if __name__ == "__main__":
    main()
