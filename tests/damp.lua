local m=require("heli_sling_damp")
local cfg={cable_length_m=2,model_gain=.85,model_tau_s=.20,model_delay_s=.08,lead_n_deg=0,lead_e_deg=0,
           feedback_gain_s=.1,max_offset_mps=.12,max_residual_mps2=2}
local f=assert(m.new(cfg))
local dt=.04
local cn,ce={},{}
local pred_n,pred_e=0,0
for i=1,800 do
    local t=i*dt
    cn[i]=.4*math.sin(.7*t)+.8*math.sin(1.5*t)
    ce[i]=.3*math.cos(.6*t)+.3*math.sin(2*t)
    local k=math.max(1,i-2)
    if i==1 then pred_n,pred_e=cn[1],ce[1] end
    local alpha=1-math.exp(-dt/cfg.model_tau_s)
    pred_n=pred_n+alpha*(cn[k]-pred_n)
    pred_e=pred_e+alpha*(ce[k]-pred_e)
    local vn,ve,ready,rn,re,fault=f:update(dt,cn[i],ce[i],.85*pred_n+.23,.85*pred_e-.11)
    assert(not fault and math.abs(vn)<1e-7 and math.abs(ve)<1e-7)
    if i>300 then assert(ready and math.abs(rn)<1e-6 and math.abs(re)<1e-6) end
end
-- Unit peak response in the swing band. Orthogonal axes share a vector speed limit.
f:reset()
local w=math.sqrt(9.80665/2)
local peak=0
for i=1,1500 do
    local t=i*dt
    local an=1.5*math.cos(t*w)
    local ae=1.5*math.sin(t*w)
    local vn,ve,ready,rn,re,fault=f:update(dt,0,0,an,ae)
    assert(not fault)
    assert(vn^2+ve^2<.120001^2)
    if i>500 then
        peak=math.max(peak,math.sqrt(vn^2+ve^2))
        assert(ready and math.abs(rn-an)<.02 and math.abs(re-ae)<.02)
    end
end
assert(peak>.1199 and peak<.1201)
local n,e,ready,_,_,fault=f:update(.2,0,0,0,0)
assert(fault and not ready and n==0 and e==0)
n,e,ready=f:update(dt,0,0,0,0)
assert(not ready and n==0 and e==0)
-- A separately measured phase lag rotates the reference toward the positive
-- quadrature at the configured rope frequency.
cfg.lead_n_deg=100; cfg.lead_e_deg=45
cfg.max_offset_mps=.4
local advanced=assert(m.new(cfg))
for i=1,900 do
    local t=i*dt
    local signal=math.sin(w*t)
    local un,ue=advanced:update(dt,0,0,signal,signal)
    if i>600 then
        assert(math.abs(un-.1*math.sin(w*t+math.rad(100)))<.002,"wrong N phase")
        assert(math.abs(ue-.1*math.sin(w*t+math.rad(45)))<.002,"wrong E phase")
    end
end
