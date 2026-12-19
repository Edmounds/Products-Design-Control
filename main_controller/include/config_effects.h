#pragma once

// There is at most one NVS write in flight. Defer runtime changes, including
// automatic mode switches, until the writer confirms the exact settings.
enum ConfigEffect { SETTINGS, REHOME, CLIMATE, LAPSE };
struct ConfigTransition {
  ConfigEffect effect;
  uint32_t generation;
  bool temp, rh, active;
};
ConfigTransition transition;
const char *stageConfig(const Config &next,ConfigEffect effect=SETTINGS,
                        bool temp=false,bool rh=false,bool active=false) {
  if (!saveConfig(next)) return "nvs_write_failed";
  transition={effect,handledStop,temp,rh,active};
  snapshotDirty=true;
  return nullptr;
}
const char *applyConfig(bool saved) {
  writingConfig=false;
  configFault=saved?"":"nvs_write_failed";
  if (!saved) return configFault;
  const bool stopped=owner==ESTOP || transition.generation!=stopGeneration.load();
  const bool changedFan=cfg.fanHz!=stagedConfig.fanHz;
  const bool changedPump=cfg.pumpMax!=stagedConfig.pumpMax;
  const bool changedPoints=memcmp(cfg.spray,stagedConfig.spray,sizeof cfg.spray) ||
    memcmp(cfg.sprayCount,stagedConfig.sprayCount,sizeof cfg.sprayCount);
  if (transition.effect==REHOME) motorEnable(false);
  cfg=stagedConfig;
  ++configRevision;
  if (transition.effect==REHOME) { motorEnable(false); applyDirections(); }
  if (changedPump) {
    completeAction(PUMP_RUN,"pump_config_changed");
    stopPump(true);
  }
  if (owner==AUTO_SPRAY && (changedPump || changedPoints)) {
    cancelSpray();
    stopMotion();
    owner=IDLE;
  }
  if (changedFan) {
    if (ledcSetup(FAN_CHANNEL,cfg.fanHz,8)<=0) {
      setFan(0); configFault="fan_pwm_init_failed"; return configFault;
    }
    setFan(fan);
  }
  if (stopped) return "config_saved_during_estop";
  if (transition.effect==CLIMATE) {
    if (autoTemp!=transition.temp) for (float &p:requestedLamp) p=0;
    autoTemp=transition.temp;
    autoRh=transition.rh;
    sprayFault=nullptr;
  }
  if (transition.effect==LAPSE) configureTimelapse(transition.active);
  return nullptr;
}
