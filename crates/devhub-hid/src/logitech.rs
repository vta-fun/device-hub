//! Logitech HID++ 2.0 long reports on the G304/G305 receiver and G213.

use crate::transport::Channel;
use devhub_core::backend::{DeviceDriver, HubError, HubResult};
use devhub_core::model::*;
use std::collections::BTreeMap;
use std::sync::Mutex;
use std::time::{Duration, Instant};

const LONG_REPORT: u8 = 0x11;
const REPORT_LEN: usize = 20;
const DEVICE_INFO: u16 = 0x0003;
const BATTERY_LEVEL: u16 = 0x1000;
const ADJUSTABLE_DPI: u16 = 0x2201;
const REPORT_RATE: u16 = 0x8060;
const COLOR_EFFECTS: u16 = 0x8070;
const RATE_INTERVALS: [(i64, u8); 4] = [(125, 8), (250, 4), (500, 2), (1000, 1)];
const LIGHT_AREAS: [&str; 6] = ["全体", "左", "中央", "右", "矢印キー", "テンキー"];
const WAVE_DIRECTIONS: [(&str, u8); 4] = [
    ("左 → 右", 0x01),
    ("右 → 左", 0x06),
    ("中央 → 外側", 0x03),
    ("外側 → 中央", 0x08),
];

struct Link {
    channel: Channel,
    address: u8,
    software_id: u8,
}

impl Link {
    fn call(&mut self, feature: u8, function: u8, params: &[u8]) -> HubResult<[u8; 16]> {
        let command = (function << 4) | self.software_id;
        // Keep delayed replies to a previous command from matching a new one.
        self.software_id = if self.software_id == 15 {
            8
        } else {
            self.software_id + 1
        };
        let mut body = [0; REPORT_LEN - 1];
        body[..3].copy_from_slice(&[self.address, feature, command]);
        body[3..3 + params.len()].copy_from_slice(params);
        self.channel.send_report(LONG_REPORT, &body)?;

        let deadline = Instant::now() + Duration::from_millis(450);
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(HubError::Protocol("HID++ read timeout".into()));
            }
            let reply = self.channel.recv(remaining.as_millis().max(1) as i32)?;
            if reply.len() != REPORT_LEN || reply[..2] != [LONG_REPORT, self.address] {
                continue;
            }
            if reply[2..4] == [feature, command] {
                let mut data = [0; 16];
                data.copy_from_slice(&reply[4..]);
                return Ok(data);
            }
            if reply[2..5] == [0xff, feature, command] {
                return Err(HubError::Protocol(format!(
                    "HID++ {feature:02x}/{function:x}: error {:02x}",
                    reply[5]
                )));
            }
        }
    }

    fn feature(&mut self, id: u16) -> HubResult<Option<u8>> {
        let idx = self.call(0, 0, &id.to_be_bytes())?[0];
        Ok((idx != 0).then_some(idx))
    }

    fn firmware(&mut self) -> HubResult<Option<String>> {
        let Some(feature) = self.feature(DEVICE_INFO)? else {
            return Ok(None);
        };
        let count = self.call(feature, 0, &[])?[0];
        for entity in 0..count.min(8) {
            let reply = self.call(feature, 1, &[entity])?;
            if reply[0] == 0 {
                return Ok(Some(format!(
                    "{:02x}.{:02x}.{:04x}",
                    reply[4],
                    reply[5],
                    be16(&reply[6..])
                )));
            }
        }
        Ok(None)
    }
}

struct Dpi {
    feature: u8,
    min: u32,
    max: u32,
    step: u32,
}

impl Dpi {
    fn discover(link: &mut Link, feature: u8) -> HubResult<Self> {
        let list = link.call(feature, 1, &[0])?;
        // The G304/G305 reports a linear range: min, 0xe000 | step, max.
        let min = u32::from(be16(&list[1..]));
        let encoded_step = be16(&list[3..]);
        let max = u32::from(be16(&list[5..]));
        let step = u32::from(encoded_step & 0x1fff);
        if list[0] != 0
            || min == 0
            || encoded_step <= 0xe000
            || max < min
            || !(max - min).is_multiple_of(step)
        {
            return Err(HubError::Protocol("HID++ DPI range".into()));
        }
        Ok(Self {
            feature,
            min,
            max,
            step,
        })
    }

    fn read(&self, link: &mut Link) -> HubResult<u32> {
        let reply = link.call(self.feature, 2, &[0])?;
        let dpi = u32::from(be16(&reply[1..]));
        if reply[0] != 0 || !(self.min..=self.max).contains(&dpi) {
            return Err(HubError::Protocol("HID++ current DPI".into()));
        }
        Ok(dpi)
    }
}

struct ReportRate {
    feature: u8,
    setting: &'static str,
    intervals: Vec<(i64, u8)>,
}

impl ReportRate {
    fn discover(link: &mut Link, setting: &'static str) -> HubResult<Option<Self>> {
        let Some(feature) = link.feature(REPORT_RATE)? else {
            return Ok(None);
        };
        let mask = link.call(feature, 0, &[])?[0];
        let intervals: Vec<_> = RATE_INTERVALS
            .into_iter()
            .filter(|&(_, interval)| mask & (1 << (interval - 1)) != 0)
            .collect();
        Ok((!intervals.is_empty()).then_some(Self {
            feature,
            setting,
            intervals,
        }))
    }

    fn read(&self, link: &mut Link) -> HubResult<Option<SettingValue>> {
        let interval = link.call(self.feature, 1, &[])?[0];
        Ok(self
            .intervals
            .iter()
            .find(|&&(_, ms)| ms == interval)
            .map(|&(hz, _)| SettingValue::Choice(hz)))
    }
}

struct Logitech {
    info: DeviceInfo,
    caps: Capabilities,
    dpi: Option<Dpi>,
    report_rate: Option<ReportRate>,
    battery: Option<u8>,
    lighting: Option<u8>,
    session: Mutex<Session>,
}

struct Session {
    link: Link,
    lighting: BTreeMap<u8, LightingState>,
}

pub(crate) fn open(dev: hidapi::HidDevice, mut info: DeviceInfo) -> HubResult<impl DeviceDriver> {
    let wireless = info.kind == DeviceKind::Mouse;
    let mut link = Link {
        channel: Channel::open(dev, REPORT_LEN, REPORT_LEN),
        // C53F is a single-device LIGHTSPEED receiver. The paired mouse is slot 1.
        address: if wireless { 1 } else { 0xff },
        software_id: 8,
    };
    let dpi = if wireless {
        let feature = link
            .feature(ADJUSTABLE_DPI)?
            .ok_or(HubError::Unsupported("HID++ DPI"))?;
        Some(Dpi::discover(&mut link, feature)?)
    } else {
        None
    };
    let battery = if wireless {
        link.feature(BATTERY_LEVEL)?
    } else {
        None
    };
    let lighting = if wireless {
        None
    } else {
        let feature = link
            .feature(COLOR_EFFECTS)?
            .ok_or(HubError::Unsupported("G213 lighting"))?;
        if link.call(feature, 0, &[])?[0] != LIGHT_AREAS.len() as u8 {
            return Err(HubError::Protocol("G213 lighting zone count".into()));
        }
        Some(feature)
    };
    let report_rate = ReportRate::discover(
        &mut link,
        if wireless {
            "polling_wireless"
        } else {
            "polling_wired"
        },
    )?;
    info.firmware = link.firmware().ok().flatten();
    info.battery = battery.and_then(|feature| read_battery(&mut link, feature).ok());

    let mut caps = Capabilities::empty();
    caps.battery = battery.is_some();
    caps.mouse = dpi.as_ref().map(|dpi| MouseCaps {
        dpi_min: dpi.min,
        dpi_max: dpi.max,
        dpi_step: dpi.step,
        min_stages: 1,
        max_stages: 1,
        xy_split: false,
        stage_colors: false,
        stage_toggle: false,
        buttons: vec![],
        button_kinds: vec![],
        require_left_click: false,
        macros: None,
        live_buttons: vec![],
        adaptive_dpi: None,
    });
    if let Some(rate) = &report_rate {
        caps.settings.push(SettingSpec::choice(
            rate.setting,
            if wireless {
                section::PERFORMANCE
            } else {
                section::KEYBOARD
            },
            "ポーリングレート",
            rate.intervals
                .iter()
                .map(|&(hz, _)| ChoiceOpt::new(hz, format!("{hz} Hz")))
                .collect(),
        ));
    }
    if lighting.is_some() {
        caps.lighting = LIGHT_AREAS
            .iter()
            .enumerate()
            .map(|(id, name)| light_area(id as u8, name))
            .collect();
    }
    Ok(Logitech {
        info,
        caps,
        dpi,
        report_rate,
        battery,
        lighting,
        session: Mutex::new(Session {
            link,
            lighting: BTreeMap::new(),
        }),
    })
}

impl DeviceDriver for Logitech {
    fn info(&self) -> DeviceInfo {
        self.info.clone()
    }

    fn caps(&self) -> Capabilities {
        self.caps.clone()
    }

    fn read(&self) -> HubResult<DeviceState> {
        let mut session = self.session.lock().unwrap_or_else(|p| p.into_inner());
        let mut state = DeviceState {
            profile: ProfileState::default(),
            settings: BTreeMap::new(),
            mouse: None,
            keyboard: None,
            lighting: session.lighting.clone(),
            peq: None,
        };
        if let Some(rate) = &self.report_rate {
            if let Some(value) = rate.read(&mut session.link)? {
                state.settings.insert(rate.setting.into(), value);
            }
        }
        if let Some(dpi) = &self.dpi {
            state.mouse = Some(MouseState {
                stages: vec![DpiStage {
                    x: dpi.read(&mut session.link)?,
                    y: None,
                    color: Rgb::default(),
                    enabled: true,
                }],
                active_stage: 0,
                buttons: vec![],
                macros: vec![],
                adaptive: None,
            });
        }
        if let Some(feature) = self.lighting {
            for area in &self.caps.lighting {
                if let std::collections::btree_map::Entry::Vacant(entry) =
                    state.lighting.entry(area.id)
                {
                    // The G213 returns the instantaneous RGB, but doesn't report its active effect.
                    let reply = session.link.call(feature, 12, &[area.id])?;
                    if reply[0] == area.id {
                        entry.insert(sampled_light(Rgb::new(reply[1], reply[2], reply[3])));
                    }
                }
            }
        }
        Ok(state)
    }

    fn apply(&self, change: &Change) -> HubResult<()> {
        let mut session = self.session.lock().unwrap_or_else(|p| p.into_inner());
        match change {
            Change::DpiStages { stages, active } => {
                let dpi = self.dpi.as_ref().ok_or(HubError::Unsupported("DPI"))?;
                let [stage] = stages.as_slice() else {
                    return Err(HubError::Invalid("DPI ステージは 1 件です".into()));
                };
                if *active != 0
                    || stage.y.is_some()
                    || !stage.enabled
                    || !(dpi.min..=dpi.max).contains(&stage.x)
                    || !(stage.x - dpi.min).is_multiple_of(dpi.step)
                {
                    return Err(HubError::Invalid("DPI".into()));
                }
                let [high, low] = (stage.x as u16).to_be_bytes();
                session.link.call(dpi.feature, 3, &[0, high, low])?;
                if dpi.read(&mut session.link)? != stage.x {
                    return Err(HubError::Protocol("HID++ DPI readback".into()));
                }
            }
            Change::ActiveStage(0) if self.dpi.is_some() => {}
            Change::Setting {
                id,
                value: SettingValue::Choice(hz),
            } => {
                let rate = self
                    .report_rate
                    .as_ref()
                    .filter(|rate| rate.setting == id)
                    .ok_or(HubError::Unsupported("setting"))?;
                let &(_, interval) = rate
                    .intervals
                    .iter()
                    .find(|&&(value, _)| value == *hz)
                    .ok_or_else(|| HubError::Invalid("ポーリングレート".into()))?;
                session.link.call(rate.feature, 2, &[interval])?;
                if rate.read(&mut session.link)? != Some(SettingValue::Choice(*hz)) {
                    return Err(HubError::Protocol("HID++ report rate readback".into()));
                }
            }
            Change::Lighting { area, state } => {
                let feature = self.lighting.ok_or(HubError::Unsupported("lighting"))?;
                let params = lighting_params(*area, state)?;
                session.link.call(feature, 3, &params)?;
                if *area == 0 {
                    session.lighting.clear();
                } else {
                    session.lighting.remove(&0);
                }
                session.lighting.insert(*area, state.clone());
            }
            _ => return Err(HubError::Unsupported("change")),
        }
        Ok(())
    }

    fn battery(&self) -> HubResult<Battery> {
        let feature = self.battery.ok_or(HubError::Unsupported("battery"))?;
        read_battery(
            &mut self.session.lock().unwrap_or_else(|p| p.into_inner()).link,
            feature,
        )
    }
}

fn be16(bytes: &[u8]) -> u16 {
    u16::from_be_bytes([bytes[0], bytes[1]])
}

fn read_battery(link: &mut Link, feature: u8) -> HubResult<Battery> {
    let data = link.call(feature, 0, &[])?;
    Ok(Battery {
        percent: (data[0] <= 100).then_some(data[0]),
        charging: false,
    })
}

fn light_area(id: u8, name: &str) -> LightArea {
    let mut effects = vec![LightEffect::new(1, "固定色").color().still()];
    if id == 0 {
        effects.extend([
            LightEffect::new(2, "ブリージング").color(),
            LightEffect::new(3, "カラーサイクル"),
            LightEffect::new(4, "ウェーブ").dir(),
        ]);
    }
    LightArea {
        id,
        name: name.into(),
        effects,
        brightness_max: 100,
        speed_max: 100,
        directions: WAVE_DIRECTIONS
            .iter()
            .map(|&(label, _)| label.into())
            .collect(),
        switchable: true,
        zones: vec![],
        per_key: false,
        direct_drive: false,
        live_readback: false,
    }
}

fn sampled_light(color: Rgb) -> LightingState {
    LightingState {
        on: color != Rgb::default(),
        effect: 1,
        color,
        brightness: 100,
        speed: 50,
        direction: 0,
        per_key: BTreeMap::new(),
        zone_on: vec![],
        palette: vec![],
        palette_sel: 0,
        color_correction: None,
    }
}

fn lighting_params(area: u8, state: &LightingState) -> HubResult<[u8; 13]> {
    if usize::from(area) >= LIGHT_AREAS.len()
        || !(1..=4).contains(&state.effect)
        || (area != 0 && state.effect != 1)
        || state.brightness > 100
        || state.speed > 100
        || usize::from(state.direction) >= WAVE_DIRECTIONS.len()
    {
        return Err(HubError::Invalid("G213 ライティング".into()));
    }
    // The final byte stays zero: apply only to RAM, never to startup settings.
    let mut params = [0; 13];
    params[0] = area;
    if !state.on {
        return Ok(params);
    }
    params[1] = state.effect;
    let rgb = [state.color.r, state.color.g, state.color.b];
    // The UI's higher speed corresponds to a shorter period (1–20 s).
    let period = (20_000u16 - u16::from(state.speed) * 190).to_be_bytes();
    match state.effect {
        1 => {
            let scale =
                |value: u8| ((u16::from(value) * u16::from(state.brightness) + 50) / 100) as u8;
            params[2..5].copy_from_slice(&rgb.map(scale));
            params[5] = 2; // Instant transition.
        }
        2 => {
            params[2..5].copy_from_slice(&rgb);
            params[5..7].copy_from_slice(&period);
            params[8] = state.brightness;
        }
        3 => {
            params[2..5].fill(0xff);
            params[7..9].copy_from_slice(&period);
            params[9] = state.brightness;
        }
        4 => {
            params[7..9].copy_from_slice(&period);
            params[9] = WAVE_DIRECTIONS[usize::from(state.direction)].1;
            params[10] = state.brightness;
            params[11] = period[0];
        }
        _ => unreachable!(),
    }
    Ok(params)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn link(address: u8) -> Link {
        Link {
            channel: Channel::mock(),
            address,
            software_id: 8,
        }
    }

    #[test]
    fn g304_matches_long_reply_by_address_feature_and_software_id() {
        let mut link = link(1);
        let mut response = [0; REPORT_LEN];
        response[..7].copy_from_slice(&[0x11, 1, 0, 8, 0x1a, 0, 1]);
        let mut wrong_address = response;
        wrong_address[1] = 0xff;
        let mut stale = response;
        stale[3] = 0x0f;
        let mut wrong_feature = response;
        wrong_feature[2] = 0x02;
        for reply in [&wrong_address, &stale, &wrong_feature, &response] {
            link.channel.mock_reply(reply);
        }
        assert_eq!(link.feature(ADJUSTABLE_DPI).unwrap(), Some(0x1a));
        let mut request = [0; REPORT_LEN];
        request[..6].copy_from_slice(&[0x11, 1, 0, 8, 0x22, 0x01]);
        assert_eq!(link.channel.mock_sent(), vec![request]);
    }

    #[test]
    fn g304_decodes_sensor_and_rate_fixtures() {
        let mut link = link(1);
        // Anonymized long-report replies from the G304/G305 receiver.
        for prefix in [
            &[0x11, 1, 0x1a, 0x18, 0, 0, 0xc8, 0xe0, 0x32, 0x2e, 0xe0][..],
            &[0x11, 1, 0x1a, 0x29, 0, 0x06, 0x40, 0x03, 0x20],
            &[0x11, 1, 0, 0x0a, 0x09],
            &[0x11, 1, 0x09, 0x0b, 0x8b],
            &[0x11, 1, 0x09, 0x1c, 0x02],
        ] {
            let mut report = [0; REPORT_LEN];
            report[..prefix.len()].copy_from_slice(prefix);
            link.channel.mock_reply(&report);
        }
        let dpi = Dpi::discover(&mut link, 0x1a).unwrap();
        assert_eq!((dpi.min, dpi.max, dpi.step), (200, 12000, 50));
        assert_eq!(dpi.read(&mut link).unwrap(), 1600);
        let rate = ReportRate::discover(&mut link, "polling_wireless")
            .unwrap()
            .unwrap();
        assert_eq!(rate.intervals, RATE_INTERVALS);
        assert_eq!(
            rate.read(&mut link).unwrap(),
            Some(SettingValue::Choice(500))
        );
    }

    #[test]
    fn g213_rejects_a_device_error_instead_of_acknowledging_a_write() {
        let mut link = link(0xff);
        let mut error = [0; REPORT_LEN];
        error[..6].copy_from_slice(&[0x11, 0xff, 0xff, 0x0c, 0x38, 0x02]);
        link.channel.mock_reply(&error);
        assert!(
            matches!(link.call(0x0c, 3, &[1]), Err(HubError::Protocol(message)) if message.ends_with("error 02"))
        );
    }

    #[test]
    fn g213_encodes_ram_only_zone_and_whole_keyboard_effects() {
        let mut state = sampled_light(Rgb::new(255, 64, 0));
        state.brightness = 50;
        let fixed = lighting_params(1, &state).unwrap();
        assert_eq!(fixed, [1, 1, 128, 32, 0, 2, 0, 0, 0, 0, 0, 0, 0]);
        state.effect = 4;
        state.speed = 100;
        state.direction = 3;
        assert!(lighting_params(1, &state).is_err());
        let wave = lighting_params(0, &state).unwrap();
        assert_eq!(wave, [0, 4, 0, 0, 0, 0, 0, 0x03, 0xe8, 0x08, 50, 0x03, 0]);
        state.on = false;
        assert_eq!(lighting_params(0, &state).unwrap(), [0; 13]);
    }
}
