local damp = require("heli_sling_damp")
local cfg = {adaptive=2, feedback_gain_s=.25, max_offset_mps=.20, max_residual_mps2=2,
    cable_length_m=2, period_s=2.5, reference_kg=2.5, full_kg=5, heavy_gain_s=.08,
    noise_mps2=.008, model_gain=.83, model_tau_s=.14, model_delay_s=.06,
    lead_n_deg=98, lead_e_deg=108}
assert(damp.new(cfg) == nil, "fast actuation needs a weighed machine")
cfg.airframe_kg=10
local f=assert(damp.new(cfg))
local i=0
local function sample(amplitude, mass)
    i=i+1
    local angle=2*math.pi*i*.04/cfg.period_s
    local n,e,ready,_,_,fault,reason=f:update(.04,0,0,amplitude*math.sin(angle),
        .3*amplitude*math.cos(angle),mass)
    assert(n*n+e*e<=.200001^2)
    if fault then assert(not ready and n==0 and e==0) end
    return fault,reason
end
for j=1,200 do assert(not sample(0,2.5-2e-12)) end
assert(f.adapt_state==2,"lower endpoint roundoff must be accepted")
for j=1,20 do assert(not sample(.25,3)) end
assert(f.episode_s>0)
for j=1,400 do assert(not sample(0,3)) end
assert(f.episode_s==0 and f.adapt_state==2,"a full quiet period must renew the budget")
local tripped=false
for j=1,400 do
    local fault,why=sample(.2,3)
    if fault then
        assert(why=="burst" and f.gain==0,"persistent swing must exhaust the fast episode")
        tripped=true
        break
    end
end
assert(tripped,"fast mode kept acting beyond its episode budget")
for j=1,200 do assert(not sample(.1,2.49)) end
assert(f.adapt_state==1 and f.gain==0,"meaningfully underweight loads must wait")
