local damping = require("heli_sling_damp")
local filter = assert(damping.new({
    adaptive=3, cable_length_m=30, period_s=0, model_gain=0.83,
    model_tau_s=0.14, model_delay_s=0.06, feedback_gain_s=0.25,
    max_offset_mps=0.2, max_residual_mps2=2, lead_n_deg=90, lead_e_deg=90,
    airframe_kg=10, reference_kg=2.5, full_kg=5, heavy_gain_s=0.08,
    noise_mps2=1e-200, min_decay_frac=0,
}))

-- Even a squared noise floor below double precision must leave a stationary
-- load stationary. Exercise both passive priming and selected operation.
for i = 1, 5000 do
    local passive = i <= 3000
    local n, e, _, _, _, fault = filter:update(0.005, 0, 0, 0, 0, 3, passive, 0, 0)
    assert(not fault and n == 0 and e == 0 and filter.activity == 0)
    assert(filter.episode_s == 0 and #filter.motion.history <= 26)
end
local _, _, _, _, _, fault = filter:update(0.04, 0, 0, 0, 0, 3, true, 0/0, 0)
assert(fault and filter.time == 0 and not filter.motion)
