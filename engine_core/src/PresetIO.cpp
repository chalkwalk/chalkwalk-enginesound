#include "es/PresetIO.h"
#include <nlohmann/json.hpp>
#include <algorithm>

namespace es {
using json = nlohmann::json;

NLOHMANN_JSON_SERIALIZE_ENUM(Layout, {{Layout::Inline, "inline"}, {Layout::V, "v"},
                                      {Layout::Flat, "flat"}, {Layout::Single, "single"}})
NLOHMANN_JSON_SERIALIZE_ENUM(Collector, {{Collector::FourIntoOne, "all_into_one"},
                                         {Collector::FourTwoOne, "four_two_one"},
                                         {Collector::PerBank, "per_bank"}})
NLOHMANN_JSON_SERIALIZE_ENUM(Crossover, {{Crossover::None, "none"}, {Crossover::HPipe, "h_pipe"},
                                         {Crossover::XPipe, "x_pipe"}})
NLOHMANN_JSON_SERIALIZE_ENUM(Muffler, {{Muffler::StraightThrough, "straight_through"},
                                       {Muffler::Chambered, "chambered"},
                                       {Muffler::TurboStyle, "turbo"},
                                       {Muffler::None, "none"}})
NLOHMANN_JSON_SERIALIZE_ENUM(FuelSystem, {{FuelSystem::Carburettor, "carburettor"},
                                          {FuelSystem::Port, "port"}, {FuelSystem::Direct, "direct"}})
NLOHMANN_JSON_SERIALIZE_ENUM(CutMode, {{CutMode::Fuel, "fuel"}, {CutMode::Spark, "spark"}})

static json pipe(const PipeSpec& p) { return {{"length", p.length}, {"diameter", p.diameter}}; }
static PipeSpec pipe(const json& j, PipeSpec d) {
  if (!j.is_object()) return d;
  return {j.value("length", d.length), j.value("diameter", d.diameter)};
}

std::string serializeConfig(const CarConfig& c) {
  const auto& e = c.engine;
  const auto& x = c.exhaust;
  json heads = json::array();
  for (auto& h : x.headers) heads.push_back(pipe(h));
  json j = {
      {"name", c.name},
      {"engine",
       {{"layout", e.layout}, {"cylinders", e.cylinders}, {"bankAngleDeg", e.bankAngleDeg},
        {"crankPinDeg", e.crankPinDeg}, {"firingOrder", e.firingOrder}, {"bank", e.bank},
        {"bore", e.bore}, {"stroke", e.stroke}, {"conRod", e.conRod},
        {"compressionRatio", e.compressionRatio},
        {"valves", {{"evo", e.valves.evoDeg}, {"evc", e.valves.evcDeg}, {"ivo", e.valves.ivoDeg}, {"ivc", e.valves.ivcDeg}}},
        {"redlineRpm", e.redlineRpm}, {"idleRpm", e.idleRpm}, {"inertia", e.inertia}, {"peakBmep", e.peakBmep}, {"peakBmepAt", e.peakBmepAt},
        {"fuel", [&] {
           json f = {{"system", e.fuel.system}, {"overrunCut", e.fuel.overrunCut},
                     {"overrunRetardDeg", e.fuel.overrunRetardDeg}, {"limiter", e.fuel.limiter}, {"heldShift", e.fuel.heldShift}};
           if (e.fuel.filmX >= 0.f) f["filmX"] = e.fuel.filmX;
           if (e.fuel.filmTauS > 0.f) f["filmTauS"] = e.fuel.filmTauS;
           if (!e.fuel.source.empty()) f["source"] = e.fuel.source;
           return f;
         }()}}},
      {"exhaust",
       {{"headers", heads}, {"collector", x.collector}, {"crossover", x.crossover},
        {"secondary", pipe(x.secondary)}, {"midPipe", pipe(x.midPipe)}, {"crossPipe", pipe(x.crossPipe)},
        {"cat", x.cat}, {"catBody", pipe(x.catBody)}, {"resonator", x.resonator}, {"muffler", x.muffler},
        {"mufflerVolume", x.mufflerVolume}, {"mufflerLength", x.mufflerLength}, {"outlets", x.outlets},
        {"tailpipe", pipe(x.tailpipe)}}},
      {"intake",
       {{"runner", pipe(c.intake.runner)}, {"plenumVolume", c.intake.plenumVolume},
        {"throttleDiameter", c.intake.throttleDiameter}, {"duct", pipe(c.intake.duct)},
        {"airboxVolume", c.intake.airboxVolume}, {"snorkel", pipe(c.intake.snorkel)}}},
      {"car",
       {{"gearRatios", c.car.gearRatios}, {"finalDrive", c.car.finalDrive}, {"wheelRadius", c.car.wheelRadius},
        {"mass", c.car.mass}, {"cdA", c.car.cdA}, {"rollCoeff", c.car.rollCoeff},
        {"brakeTorqueMax", c.car.brakeTorqueMax},
        {"straightCut", c.car.straightCut}, {"inlineShafts", c.car.inlineShafts}}},
      {"combustion",
       {{"covIdle", c.combustion.covIdle}, {"covLoad", c.combustion.covLoad},
        {"noise", c.combustion.noise}, {"seed", c.combustion.seed}}},
      {"turbo",
       {{"fitted", c.turbo.fitted}, {"compressorDiameter", c.turbo.compressorDiameter},
        {"turbineAR", c.turbo.turbineAR}, {"mainBlades", c.turbo.mainBlades},
        {"splitterBlades", c.turbo.splitterBlades}, {"wastegateBoostPa", c.turbo.wastegateBoostPa},
        {"blowOffValve", c.turbo.blowOffValve}}}};
  if (e.motor.fitted) {
    const auto& m = e.motor;
    j["engine"]["motor"] = {{"peakTorque", m.peakTorque}, {"peakPowerW", m.peakPowerW}, {"fadeRpm", m.fadeRpm}, {"fadePower", m.fadePower}, {"limiterBandRpm", m.limiterBandRpm}, {"liftRegenNm", m.liftRegenNm},
                            {"frontShare", m.frontShare}, {"polePairs", m.polePairs}, {"slots", m.slots},
                            {"teeth", {m.z1, m.z2, m.z3, m.z4}}, {"pwmFrontHz", m.pwmFrontHz}, {"pwmRearHz", m.pwmRearHz},
                            {"source", m.source}};
  }
  if (const auto& s = c.engine.supercharger; s.fitted)
    j["engine"]["supercharger"] = {{"lobes", s.lobes}, {"displacement", s.displacement}, {"ratio", s.ratio}, {"delivery", s.delivery}, {"source", s.source}};
  return j.dump(2);
}

std::optional<CarConfig> parseConfig(std::string_view text, std::string* err) {
  auto fail = [&](const std::string& m) -> std::optional<CarConfig> { if (err) *err = m; return std::nullopt; };
  json j = json::parse(text, nullptr, false);
  if (j.is_discarded() || !j.is_object()) return fail("not valid JSON");
  try {
    CarConfig c;
    c.name = j.value("name", std::string("unnamed"));
    if (!j.contains("engine")) return fail("missing \"engine\"");
    json je = j["engine"];
    if (je.contains("supercharger")) {
      const json& js = je["supercharger"];
      auto& s = c.engine.supercharger;
      s.fitted = true;
      s.lobes = js.value("lobes", s.lobes); s.displacement = js.value("displacement", s.displacement); s.ratio = js.value("ratio", s.ratio); s.delivery = js.value("delivery", s.delivery);
      s.source = js.value("source", std::string());
      if (s.lobes < 2 || s.lobes > 6 || !(s.displacement > 0.f) || !(s.ratio > 0.f) || !(s.delivery > 0.3f && s.delivery <= 1.f)) return fail("engine.supercharger: lobes 2 to 6, displacement and ratio over 0, delivery 0.3 to 1");
    }
    if (je.contains("motor")) {
      const json& jm = je["motor"];
      auto& m = c.engine.motor;
      m.fitted = true;
      m.peakTorque = jm.value("peakTorque", m.peakTorque); m.peakPowerW = jm.value("peakPowerW", m.peakPowerW);
      m.fadeRpm = jm.value("fadeRpm", m.fadeRpm); m.fadePower = jm.value("fadePower", m.fadePower);
      m.limiterBandRpm = jm.value("limiterBandRpm", m.limiterBandRpm);
      m.liftRegenNm = jm.value("liftRegenNm", m.liftRegenNm); m.frontShare = jm.value("frontShare", m.frontShare);
      m.polePairs = jm.value("polePairs", m.polePairs); m.slots = jm.value("slots", m.slots);
      const auto z = jm.value("teeth", std::vector<int>{m.z1, m.z2, m.z3, m.z4});
      if (z.size() != 4) return fail("engine.motor: teeth needs four counts");
      m.z1 = z[0]; m.z2 = z[1]; m.z3 = z[2]; m.z4 = z[3];
      m.pwmFrontHz = jm.value("pwmFrontHz", m.pwmFrontHz); m.pwmRearHz = jm.value("pwmRearHz", m.pwmRearHz);
      m.source = jm.value("source", std::string());
      if (m.peakTorque <= 0.f || m.peakPowerW <= 0.f || m.fadeRpm < 0.f || m.fadePower < 0.f || m.limiterBandRpm < 1.f || m.frontShare < 0.f || m.frontShare > 1.f || m.polePairs < 1 ||
          *std::min_element(z.begin(), z.end()) < 8 || m.pwmFrontHz < 2000.f || m.pwmRearHz < 2000.f)
        return fail("engine.motor: values out of range");
      // the cylinder fields stand empty: one that never runs
      if (!je.contains("cylinders")) { je["cylinders"] = 1; je["crankPinDeg"] = {0.f}; je["firingOrder"] = {1}; je["layout"] = "single"; }
    }
    for (const char* k : {"cylinders", "crankPinDeg", "firingOrder"})
      if (!je.contains(k)) return fail(std::string("engine: missing \"") + k + "\"");
    auto& e = c.engine;
    e.layout = je.value("layout", Layout::Inline);
    e.cylinders = je["cylinders"].get<int>();
    e.bankAngleDeg = je.value("bankAngleDeg", 0.f);
    e.crankPinDeg = je["crankPinDeg"].get<std::vector<float>>();
    e.firingOrder = je["firingOrder"].get<std::vector<int>>();
    e.bank = je.value("bank", std::vector<int>(e.cylinders, 0));
    e.bore = je.value("bore", e.bore); e.stroke = je.value("stroke", e.stroke);
    e.conRod = je.value("conRod", e.conRod); e.compressionRatio = je.value("compressionRatio", e.compressionRatio);
    if (je.contains("valves")) {
      const json& v = je["valves"];
      e.valves.evoDeg = v.value("evo", e.valves.evoDeg); e.valves.evcDeg = v.value("evc", e.valves.evcDeg);
      e.valves.ivoDeg = v.value("ivo", e.valves.ivoDeg); e.valves.ivcDeg = v.value("ivc", e.valves.ivcDeg);
    }
    e.redlineRpm = je.value("redlineRpm", e.redlineRpm); e.idleRpm = je.value("idleRpm", e.idleRpm);
    e.inertia = je.value("inertia", e.inertia);
    e.peakBmep = je.value("peakBmep", e.peakBmep);
    e.peakBmepAt = je.value("peakBmepAt", e.peakBmepAt);
    if (je.contains("fuel")) {
      const json& f = je["fuel"];
      const std::string sys = f.value("system", std::string("port"));
      if (sys != "carburettor" && sys != "port" && sys != "direct")
        return fail("engine.fuel: system must be carburettor, port or direct");
      const std::string lim = f.value("limiter", std::string("fuel"));
      if (lim != "fuel" && lim != "spark") return fail("engine.fuel: limiter must be fuel or spark");
      e.fuel.system = json(sys).get<FuelSystem>();
      e.fuel.limiter = json(lim).get<CutMode>();
      e.fuel.overrunCut = f.value("overrunCut", e.fuel.overrunCut);
      e.fuel.overrunRetardDeg = f.value("overrunRetardDeg", e.fuel.overrunRetardDeg);
      e.fuel.heldShift = f.value("heldShift", e.fuel.heldShift);
      e.fuel.filmX = f.value("filmX", e.fuel.filmX);
      e.fuel.filmTauS = f.value("filmTauS", e.fuel.filmTauS);
      e.fuel.source = f.value("source", std::string());
      if (e.fuel.overrunRetardDeg < 0.f || e.fuel.overrunRetardDeg > 90.f)
        return fail("engine.fuel: overrunRetardDeg out of range (0-90)");
    }
    if (e.peakBmep < 3e5f || e.peakBmep > 3e6f) return fail("engine: peakBmep out of range (0.3-3 MPa)");
    if (e.peakBmepAt < 0.3f || e.peakBmepAt > 1.f) return fail("engine: peakBmepAt out of range (0.3-1)");
    if (e.cylinders < 1 || e.cylinders > 16) return fail("engine: cylinders must be 1..16");
    if ((int)e.crankPinDeg.size() != e.cylinders || (int)e.firingOrder.size() != e.cylinders ||
        (int)e.bank.size() != e.cylinders)
      return fail("engine: crankPinDeg, firingOrder and bank need one entry per cylinder");
    for (int o : e.firingOrder) if (o < 1 || o > e.cylinders) return fail("engine: firing order names a cylinder that does not exist");
    if (firingAngles(e).empty()) return fail("engine: this firing order cannot be realised by the crank geometry");
    if (e.bore <= 0 || e.stroke <= 0 || e.conRod <= 0.5f * e.stroke || e.compressionRatio <= 1.5f)
      return fail("engine: bore, stroke, rod and compression ratio must be physical");
    if (e.redlineRpm <= e.idleRpm || (e.idleRpm < 200 && !e.motor.fitted)) return fail("engine: idle and redline out of range");

    auto& x = c.exhaust;
    const json jx = j.value("exhaust", json::object());
    if (jx.contains("headers"))
      for (auto& h : jx["headers"]) x.headers.push_back(pipe(h, {0.5f, 0.04f}));
    if (x.headers.empty()) x.headers.assign(e.cylinders, {0.5f, 0.04f});
    if ((int)x.headers.size() != e.cylinders) return fail("exhaust: need one header per cylinder");
    x.collector = jx.value("collector", x.collector); x.crossover = jx.value("crossover", x.crossover);
    x.secondary = pipe(jx.value("secondary", json()), x.secondary);
    x.midPipe = pipe(jx.value("midPipe", json()), x.midPipe);
    x.crossPipe = pipe(jx.value("crossPipe", json()), x.crossPipe);
    x.cat = jx.value("cat", x.cat); x.catBody = pipe(jx.value("catBody", json()), x.catBody);
    x.resonator = jx.value("resonator", x.resonator); x.muffler = jx.value("muffler", x.muffler);
    // (an unknown name would quietly become the first in its list)
    if (jx.contains("muffler") && nlohmann::json(x.muffler) != jx["muffler"]) return fail("exhaust: unknown muffler type");
    if (jx.contains("collector") && nlohmann::json(x.collector) != jx["collector"]) return fail("exhaust: unknown collector type");
    if (jx.contains("crossover") && nlohmann::json(x.crossover) != jx["crossover"]) return fail("exhaust: unknown crossover type");
    x.mufflerVolume = jx.value("mufflerVolume", x.mufflerVolume);
    x.mufflerLength = jx.value("mufflerLength", x.mufflerLength);
    x.outlets = jx.value("outlets", x.outlets); x.tailpipe = pipe(jx.value("tailpipe", json()), x.tailpipe);
    if (x.outlets < 1 || x.outlets > 2) return fail("exhaust: outlets must be 1 or 2");

    c.intake = defaultIntake(e);
    if (j.contains("intake")) {
      const json& ji = j["intake"];
      auto& in = c.intake;
      in.runner = pipe(ji.value("runner", json()), in.runner);
      in.plenumVolume = ji.value("plenumVolume", in.plenumVolume);
      in.throttleDiameter = ji.value("throttleDiameter", in.throttleDiameter);
      in.duct = pipe(ji.value("duct", json()), in.duct);
      in.airboxVolume = ji.value("airboxVolume", in.airboxVolume);
      in.snorkel = pipe(ji.value("snorkel", json()), in.snorkel);
      if (in.plenumVolume <= 0 || in.airboxVolume <= 0 || in.throttleDiameter <= 0 || in.runner.diameter <= 0)
        return fail("intake: volumes and diameters must be positive");
    }

    const json jc = j.value("car", json::object());
    c.car.gearRatios = jc.value("gearRatios", c.car.gearRatios);
    c.car.finalDrive = jc.value("finalDrive", c.car.finalDrive);
    c.car.wheelRadius = jc.value("wheelRadius", c.car.wheelRadius);
    c.car.mass = jc.value("mass", c.car.mass); c.car.cdA = jc.value("cdA", c.car.cdA);
    c.car.rollCoeff = jc.value("rollCoeff", c.car.rollCoeff);
    c.car.brakeTorqueMax = jc.value("brakeTorqueMax", c.car.brakeTorqueMax);
    c.car.straightCut = jc.value("straightCut", c.car.straightCut);
    c.car.inlineShafts = jc.value("inlineShafts", c.car.inlineShafts);
    if (c.car.gearRatios.empty()) return fail("car: need at least one gear");

    const json jb = j.value("combustion", json::object());
    c.combustion.covIdle = jb.value("covIdle", c.combustion.covIdle);
    c.combustion.covLoad = jb.value("covLoad", c.combustion.covLoad);
    c.combustion.noise = jb.value("noise", c.combustion.noise);
    c.combustion.seed = jb.value("seed", c.combustion.seed);

    const json jt = j.value("turbo", json::object());
    c.turbo.fitted = jt.value("fitted", c.turbo.fitted);
    c.turbo.compressorDiameter = jt.value("compressorDiameter", c.turbo.compressorDiameter);
    c.turbo.turbineAR = jt.value("turbineAR", c.turbo.turbineAR);
    c.turbo.mainBlades = jt.value("mainBlades", c.turbo.mainBlades);
    c.turbo.splitterBlades = jt.value("splitterBlades", c.turbo.splitterBlades);
    c.turbo.wastegateBoostPa = jt.value("wastegateBoostPa", c.turbo.wastegateBoostPa);
    c.turbo.blowOffValve = jt.value("blowOffValve", c.turbo.blowOffValve);
    return c;
  } catch (const std::exception& ex) {
    return fail(std::string("bad value: ") + ex.what());
  }
}

}  // namespace es
