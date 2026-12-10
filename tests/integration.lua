local function load_script()
    local first = assert(loadfile(SRC.."/heli_sling.lua"))()
    return function(n, dt)
        for i=1,n do
            s.t=s.t+(dt or 40)
            local fn, delay=first()
            require_ok(fn and delay, "script crashed")
            first=fn
        end
    end
end
local function configured()
    local settings={RPM_REF=1500, EMPTY=.4, LOADED=.6,CAL_KG=4,
        LENGTH=2,GAIN=.07,MODEL_K=1,TAU=.2,DELAY=.08,VMAX=.12,
        LEAD_N=0,LEAD_E=0,PROBE=0}
    for k,v in pairs(settings) do s.params["HSL_"..k]=v end
end
configured()
local tick = load_script()
local function on()
    s.sw=0;tick(2);s.sw=2
    for i=1,400 do
        s.an=.25*math.sin(2.21*s.t*.001)
        tick(1)
    end
    require_ok(s.msgs[#s.msgs]=="HSL damp ON" or s.msgs[#s.msgs-1]=="HSL damp ON" or
        (#s.writes>0 and s.writes[#s.writes].t==s.t), "did not enable")
    local found=false
    for _,w in ipairs(s.writes) do
        assert(w.d==0)
        assert(w.pd==0)
        assert(w.pn^2+w.pe^2<=.4^2+1e-7,"position cap")
        assert(w.n^2+w.e^2<=.12^2+1e-7,"speed cap")
        if w.t>s.t-2000 and math.abs(w.n)>.0001 then found=true end
    end
    assert(found,"no control response")
end
-- A high switch after arm never sends any offset, even with valid calibration.
s.sw=2; tick(200)
assert(#s.writes==0)
require_ok(math.abs(s.tele.HSkg-2)<.001,"interpolation")
on()
local function clear_once(block,unblock)
    block()
    local n=#s.writes
    tick(1)
    assert(#s.writes==n+1,"clear not issued")
    local w=s.writes[#s.writes];assert(w.n==0 and w.e==0 and w.d==0 and w.pn==0 and w.pe==0)
    tick(3)
    assert(#s.writes==n+1,"repeated offset writes")
    unblock()
    tick(200)
    assert(#s.writes==n+1,"unexpected high-switch auto-recovery")
    on()
end
clear_once(function()s.rc_ok=false end,function()s.rc_ok=true end)
clear_once(function()s.head=nil end,function()s.head=1500 end)
clear_once(function()s.head=1575 end,function()s.head=1500 end)
clear_once(function()s.mode=0 end,function()s.mode=5 end)
clear_once(function()s.ekf=false end,function()s.ekf=true end)
clear_once(function()s.vn=3 end,function()s.vn=0 end)
clear_once(function()s.av=false end,function()s.av=true end)
clear_once(function()s.armed=false end,function()s.armed=true end)
clear_once(function()s.mode=3;s.mi=16 end,function()s.mi=19 end)
local prior=#s.writes
s.sw=0;tick(1)
assert(#s.writes==prior+1 and s.writes[#s.writes].n==0)
tick(200)
require_ok(math.abs(s.tele.HSkg-2)<1e-5, "mass not independent")
s.head=nil;tick(27)
require_ok(s.tele.HSkg==-1,"stale mass")
s.head=1500;s.an=0
poscontrol.get_accel_target=nil
tick=load_script();s.sw=0;tick(130);s.sw=2
prior=#s.writes;tick(200)
assert(#s.writes==prior)
require_ok(math.abs(s.tele.HSkg-2)<1e-5,"mass-only firmware path")
-- No model or an explicitly monitor-only model must submit no offsets.
poscontrol.get_accel_target=function() return Vector3f(0,0,0) end
s.params.HSL_GAIN=0;s.params.HSL_MODEL_K=0
tick=load_script();s.sw=0;tick(2);s.sw=2;tick(400)
assert(#s.writes==prior)
s.params.HSL_MODEL_K=1
tick=load_script();s.sw=0;tick(2);s.sw=2;tick(400)
assert(#s.writes==prior)
-- An unexpected binding error during active damping must lead to a zero set.
for axis=1,2 do
    s.params.HSL_PROBE=axis
    tick=load_script();s.sw=0;tick(2);s.sw=2
    local start=s.t
    tick(28)
    local w=s.writes[#s.writes]
    assert(w.t==s.t and (axis==1 and w.e==0 and w.n~=0 or axis==2 and w.n==0 and w.e~=0))
    s.sw=0;tick(1)
    w=s.writes[#s.writes];assert(w.n==0 and w.e==0 and w.pn==0 and w.pe==0)
    s.sw=2;tick(700)
    local stop_count=#s.writes
    w=s.writes[stop_count];assert(w.n==0 and w.e==0 and w.t>start+20000)
    tick(200);assert(#s.writes==stop_count,"probe repeated without switch cycle")
end
configured()
tick=load_script();on()
local next_tick=assert(loadfile(SRC.."/heli_sling.lua"))()
s.sw=0
for i=1,2 do s.t=s.t+40; next_tick=next_tick() end
s.sw=2
for i=1,400 do s.t=s.t+40; next_tick=next_tick() end
local writes=#s.writes
local rejected=false
local real=poscontrol.set_posvelaccel_offset
poscontrol.set_posvelaccel_offset=function(self,p,v,a)
    if not rejected then rejected=true;error("synthetic failure") end
    return real(self,p,v,a)
end
s.t=s.t+40
assert(next_tick()==nil and rejected)
assert(#s.writes==writes+1 and s.writes[#s.writes].n==0 and s.writes[#s.writes].e==0)
assert(s.tele.HSkg==-1)
