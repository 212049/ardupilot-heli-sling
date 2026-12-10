local m = require('heli_sling_mass')
local est = m.new()
local cfg = {rpm_reference=1500, empty_collective=.40, loaded_collective=.60,
             known_mass_kg=4, stable_seconds=3, rpm_tolerance=.03}
local s = {eligible=true, dt_s=.04, collective=.50, rpm=1500, climb_mps=0,
           horizontal_mps=0, tilt_deg=0}
local function run(count)
    local last
    for i=1,count do last=est:update(s,cfg) end
    return last
end
cfg.rpm_reference2=1800
cfg.empty_collective2=.30
cfg.loaded_collective2=.42
s.rpm=1650
s.collective=.43
local midpoint=run(80)
assert(midpoint.stable and math.abs(midpoint.payload_kg-2)<1e-5,"2-RPM midpoint")
s.rpm=1450
assert(not run(80).stable,"below 2-RPM grid")
s.rpm=1850
assert(not run(80).stable,"above 2-RPM grid")
s.rpm=1650
cfg.loaded_collective2=.25
assert(run(80).payload_kg==nil,"invalid 2nd calibration row")
cfg.rpm_reference2=0;s.rpm=1500;s.collective=.5;est:reset()
assert(not run(74).stable)
local sample = run(10)
assert(sample.stable and math.abs(sample.payload_kg-2)<1e-5)
for _,key in ipairs({'climb_mps','horizontal_mps','tilt_deg','rpm','dt_s','eligible'}) do
    local good = s[key]
    if key=='rpm' then s[key]=1400
    elseif key=='eligible' then s[key]=false
    else s[key]=150 end
    assert(not run(1).stable,key)
    s[key]=good
    assert(not run(1).stable)
    assert(run(80).stable)
end
s.collective=.66
assert(run(78).payload_kg==nil)
s.collective=.50
s.rpm=nil
assert(not run(1).stable)
s.rpm=1500
cfg.rpm_reference=0
assert(run(80).payload_kg==nil)
assert(math.abs(run(1).collective_mean-.50)<1e-5)
cfg.rpm_reference=1500
cfg.known_mass_kg=0
assert(run(80).payload_kg==nil)
cfg.known_mass_kg=4
for _,pair in ipairs({{.4,0},{.6,4}}) do
    s.collective=pair[1]
    local out = run(76)
    assert(out.payload_kg and math.abs(out.payload_kg-pair[2])<1e-5,
           'endpoint '..pair[1]..' '..tostring(out.status)..' '..tostring(out.collective_mean))
end
