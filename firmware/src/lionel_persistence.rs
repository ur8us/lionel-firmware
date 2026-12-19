//! Two-page Lionel settings record, compatible with Astra's commit marker.
use crate::lionel::{AmDetector, AudioAgc, Ft8Depth, GainProfile, Mode, Receiver, Settings};
use crate::lionel_decoder::{DCF_STATIONS, DSC_CHANNELS, DecoderKind};
use crate::lionel_drm::{EMPTY_FAVORITES, Favorite, Favorites};
use crate::persistence::{PAGE, commit_page, crc32};

/// Eight committed two-page records in each of the two reserved sectors.
pub const JOURNAL_RECORDS: u32 = 16;
pub const RECORD_BYTES: u32 = (PAGE * 2) as u32;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WritePlan { pub index: u32, pub erase_sector: Option<u32> }

/// Append without erasing when possible. Reclamation must never erase the
/// sector containing the last validated record, including after a torn write.
pub fn write_plan(newest: Option<u32>, blank: u16) -> WritePlan {
    let sector = newest.map_or(0, |index| index / 8);
    for candidate_sector in [sector, 1 - sector] {
        for index in candidate_sector * 8..candidate_sector * 8 + 8 {
            if blank & (1 << index) != 0 {
                return WritePlan { index, erase_sector: None };
            }
        }
    }
    let reclaim = if newest.is_some() { 1 - sector } else { 0 };
    WritePlan { index: reclaim * 8, erase_sector: Some(reclaim) }
}

pub fn record(settings: Settings, sequence: u32) -> [u8; PAGE] {
    record_with_favorites(settings, sequence, &EMPTY_FAVORITES)
}

pub fn record_with_favorites(settings: Settings, sequence: u32, favorites: &Favorites) -> [u8; PAGE] {
    let mut page = [0xff; PAGE];
    page[..4].copy_from_slice(b"LNV6");
    page[4..8].copy_from_slice(&sequence.to_le_bytes());
    page[8..12].copy_from_slice(&settings.frequency.to_le_bytes());
    page[12] = settings.mode.index() as u8;
    page[13] = settings.volume;
    page[14] = settings.brightness;
    page[15] = u8::from(settings.muted);
    page[16] = settings.squelch_level();
    page[17] = settings.wfm_deemphasis_us;
    page[18..20].copy_from_slice(&settings.cw_pitch.to_le_bytes());
    page[20..24].copy_from_slice(&settings.steps[0].to_le_bytes());
    for (index, value) in settings.filter_hz.iter().enumerate() {
        page[24 + index * 2..26 + index * 2].copy_from_slice(&value.to_le_bytes());
    }
    for (index, value) in settings.steps[1..].iter().enumerate() {
        page[36 + index * 4..40 + index * 4].copy_from_slice(&value.to_le_bytes());
    }
    page[48] = settings.rotation;
    page[49] = settings.theme;
    page[50..56].copy_from_slice(&[
        settings.rf_input,
        u8::from(settings.gain().rf_auto),
        u8::from(settings.gain().if_auto),
        settings.gain().rf,
        settings.gain().if_code,
        settings.gain_profiles[2].rf,
    ]);
    page[56] = settings.am_detector as u8;
    // Backward-compatible LNV6 extension; 0xff means an older record.
    page[57]=u8::from(settings.squelch_is_enabled());
    page[58]=u8::from(settings.wfm_step==100_000);
    page[59]=0xa7; // Per-mode squelch extension, still covered by CRC/commit.
    page[60..66].copy_from_slice(&settings.squelch);
    page[66]=settings.squelch_enabled.iter().enumerate().fold(0,|bits,(i,&on)|bits|(u8::from(on)<<i));
    page[67]=0xb3;
    // Banked gains supersede the legacy IF code at byte 54. Its three
    // unused high bits hold the DCF station. Older records have them clear.
    let dcf_index = DCF_STATIONS.iter().position(|&kind| kind == settings.dcf_station).unwrap_or(0);
    page[54] |= (dcf_index as u8) << 5;
    // Banked gains supersede the legacy LF gain, a four-bit value in byte 55.
    // Zero in the high nibble denotes an older record or the default channel.
    let dsc_code = DSC_CHANNELS.iter().position(|&kind| kind == settings.dsc_channel
        && kind != DecoderKind::Dsc8414).map_or(0, |index| index as u8 + 1);
    page[55] |= dsc_code << 4;
    for (index,gain) in settings.gain_profiles.iter().enumerate() {
        let start=68+index*3;
        page[start..start+3].copy_from_slice(&[gain.rf,gain.if_code,u8::from(gain.rf_auto)|(u8::from(gain.if_auto)<<1)]);
    }
    page[77]=settings.lf_attenuator;
    page[78..80].copy_from_slice(&settings.lf_capacitor.to_le_bytes());
    page[80] = settings.audio_agc.iter().enumerate()
        .fold(0, |bits, (i, &profile)| bits | (u8::from(profile.enabled()) << i));
    page[81] = settings.audio_agc.iter().enumerate()
        .fold(0, |bits, (i, &profile)| bits | (u8::from(profile == AudioAgc::Fast) << i));
    page[82] = 0xd1;
    for (entry, favorite) in page[83..251].chunks_exact_mut(21).zip(favorites) {
        entry[..4].copy_from_slice(&favorite.hz.to_le_bytes());
        entry[4] = if favorite.vhf { 1 } else if favorite.wide { 2 } else { 0 };
        entry[5..].copy_from_slice(&favorite.label);
    }
    page[251] = u8::from(settings.rf_waterfall) | (u8::from(settings.audio_waterfall) << 1)
        | (match settings.mt63_width { 500 => 1, 2000 => 2, _ => 0 } << 2)
        | (u8::from(settings.mt63_short) << 4) | (u8::from(settings.ft8_depth == Ft8Depth::Normal) << 5)
        | (u8::from(settings.clock_autoset) << 6) | (u8::from(settings.ft8_depth == Ft8Depth::Extra) << 7);
    let crc = crc32(&page[..252]);
    page[252..].copy_from_slice(&crc.to_le_bytes());
    page
}

pub fn decode(page: &[u8; PAGE], commit: &[u8; PAGE]) -> Option<(Settings, u32)> {
    if (&page[..4] != b"LNV1"
        && &page[..4] != b"LNV2"
        && &page[..4] != b"LNV3"
        && &page[..4] != b"LNV4"
        && &page[..4] != b"LNV5"
        && &page[..4] != b"LNV6")
        || commit != &commit_page(page)
        || crc32(&page[..252]).to_le_bytes() != page[252..]
        || page[15] > 1
    {
        return None;
    }
    let mode = match page[12] {
        0 => Mode::Lsb,
        1 => Mode::Usb,
        2 => Mode::Cw,
        3 => Mode::Am,
        4 => Mode::Nfm,
        5 => Mode::Wfm,
        _ => return None,
    };
    let mut filters = [0; 6];
    for (index, filter) in filters.iter_mut().enumerate() {
        *filter = u16::from_le_bytes(page[24 + index * 2..26 + index * 2].try_into().ok()?);
    }
    let old_step = u32::from_le_bytes(page[20..24].try_into().ok()?);
    let mut steps = Settings::default().steps;
    if &page[..4] == b"LNV2"
        || &page[..4] == b"LNV3"
        || &page[..4] == b"LNV4"
        || &page[..4] == b"LNV5"
        || &page[..4] == b"LNV6"
    {
        steps[0] = old_step;
        for (index, step) in steps[1..].iter_mut().enumerate() {
            *step = u32::from_le_bytes(page[36 + index * 4..40 + index * 4].try_into().ok()?);
        }
    } else {
        // Preserve the old global step for the mode that was saved; WFM's
        // old stored value was the SSB/narrowband step, since WFM was fixed.
        steps[mode.step_index().unwrap_or(0)] = old_step;
    }
    if matches!(steps[1], 10_000 | 100_000) {
        steps[1] = 1_000;
    }
    for step in &mut steps[2..] {
        if matches!(*step, 10 | 100 | 100_000) {
            *step = 1_000;
        }
    }
    if (&page[..4] == b"LNV3" || &page[..4] == b"LNV4" || &page[..4] == b"LNV5") && page[48] > 1 {
        return None;
    }
    let is_v6 = &page[..4] == b"LNV6";
    let is_v5 = &page[..4] == b"LNV5" || is_v6;
    if is_v5 && (page[51] > 1 || page[52] > 1) {
        return None;
    }
    let am_detector = if is_v6 && page[56] != 0xff {
        *AmDetector::ALL.get(usize::from(page[56]))?
    } else {
        AmDetector::Envelope
    };
    if is_v6 && (page[57]>1 && page[57]!=0xff || page[58]>1 && page[58]!=0xff) {return None;}
    let (squelch,squelch_enabled)=if is_v6 && page[59]==0xa7 {
        if page[66]&0xc0!=0 {return None;}
        let mut levels=[0;6];levels.copy_from_slice(&page[60..66]);
        (levels,core::array::from_fn(|i|page[66]&(1<<i)!=0))
    } else {
        // Legacy squelch affected the two FM modes only.
        ([0,0,0,0,page[16],page[16]],[false,false,false,false,!is_v6||page[57]!=0,!is_v6||page[57]!=0])
    };
    let mut gain_profiles=[GainProfile{rf:if is_v5 {page[53]} else {38},if_code:if is_v5 {page[54]} else {31},rf_auto:!is_v5 || page[51]!=0,if_auto:!is_v5 || page[52]!=0};3];
    gain_profiles[2].rf=if is_v5 {page[55]} else {15};
    let (lf_attenuator,lf_capacitor)=if is_v6 && page[67]==0xb3 {
        for (index,gain) in gain_profiles.iter_mut().enumerate() {
            let start=68+index*3;let flags=page[start+2];
            if flags&!3!=0 {return None;}
            *gain=GainProfile{rf:page[start],if_code:page[start+1],rf_auto:flags&1!=0,if_auto:flags&2!=0};
        }
        (page[77],u16::from_le_bytes(page[78..80].try_into().ok()?))
    } else {(15,0)};
    let mut audio_agc = Settings::default().audio_agc;
    if is_v6 {
        // The old on/off mask still determines whether AGC is enabled.
        // An erased speed mask uses the default profile for each mode.
        let enabled = page[80];
        let fast = page[81];
        if [enabled, fast].into_iter().any(|mask| mask != 0xff && mask & 0xf0 != 0) {
            return None;
        }
        for (i, profile) in audio_agc.iter_mut().enumerate() {
            if enabled & (1 << i) == 0 {
                *profile = AudioAgc::Off;
            } else if fast != 0xff {
                *profile = if fast & (1 << i) != 0 { AudioAgc::Fast } else { AudioAgc::Slow };
            }
        }
    }
    // Older records left the last payload byte erased.
    let has_extension = is_v6 && page[251] != 0xff;
    let views = if has_extension { page[251] } else { 0 };
    let settings = Settings {
        dsc_channel: if is_v6 && page[67] == 0xb3 {
            let code = usize::from(page[55] >> 4);
            code.checked_sub(1).and_then(|index| DSC_CHANNELS.get(index))
                .copied().unwrap_or(DecoderKind::Dsc8414)
        } else {
            DecoderKind::Dsc8414
        },
        dcf_station: if is_v6 && page[67] == 0xb3 {
            DCF_STATIONS.get(usize::from(page[54] >> 5)).copied().unwrap_or(DCF_STATIONS[0])
        } else {
            DCF_STATIONS[0]
        },
        mt63_width: match (views >> 2) & 3 { 1 => 500, 2 => 2000, _ => 1000 },
        mt63_short: views & 16 != 0,
        ft8_depth: if !has_extension || views & 128 != 0 { Ft8Depth::Extra }
            else if views & 32 != 0 { Ft8Depth::Normal } else { Ft8Depth::Deep },
        rf_waterfall: views & 1 != 0,
        audio_waterfall: views & 2 != 0,
        clock_autoset: if has_extension { views & 64 != 0 } else { Settings::default().clock_autoset },
        squelch_enabled,
        audio_agc,
        wfm_step: if is_v6 && page[58] == 0 { 50_000 } else { crate::lionel::WFM_TUNING_STEP },
        am_detector,
        frequency: u32::from_le_bytes(page[8..12].try_into().ok()?),
        mode,
        volume: page[13],
        brightness: page[14],
        muted: page[15] != 0,
        squelch,
        wfm_deemphasis_us: page[17],
        cw_pitch: u16::from_le_bytes(page[18..20].try_into().ok()?),
        rotation: if is_v6 {
            page[48]
        } else if (&page[..4] == b"LNV3" || &page[..4] == b"LNV4" || is_v5) && page[48] == 1 {
            2
        } else {
            0
        },
        theme: if &page[..4] == b"LNV4" || is_v5 {
            page[49]
        } else {
            0
        },
        rf_input: if is_v5 { page[50] } else { 2 },
        gain_profiles,lf_attenuator,lf_capacitor,
        steps,
        filter_hz: filters,
    };
    if !Receiver::default().prepare(settings) {
        return None;
    }
    Some((settings, u32::from_le_bytes(page[4..8].try_into().ok()?)))
}

/// Read the extension only after the containing journal record is validated.
pub fn decode_favorites(page: &[u8; PAGE]) -> Favorites {
    let mut favorites = EMPTY_FAVORITES;
    if &page[..4] == b"LNV6" && page[82] == 0xd1 {
        for (entry, favorite) in page[83..251].chunks_exact(21).zip(&mut favorites) {
            let hz = u32::from_le_bytes(entry[..4].try_into().unwrap());
            if !(crate::lionel::MIN_FREQUENCY..=crate::lionel::MAX_FREQUENCY).contains(&hz)
                || entry[4] > 2
                || (entry[4] == 1 && hz < 40_000_000)
            {
                continue;
            }
            *favorite = Favorite {
                hz,
                vhf: entry[4] == 1,
                wide: entry[4] == 2,
                label: entry[5..].try_into().unwrap(),
            };
        }
    }
    favorites
}

/// Import the common fields of an existing valid Astra record.
pub fn import_astra(page: &[u8; PAGE], commit: &[u8; PAGE]) -> Option<(Settings, u32)> {
    let (old, sequence) = crate::persistence::decode(page, commit)?;
    let frequency = u32::try_from(old.dial).ok()?;
    let settings = Settings {
        frequency,
        mode: match old.mode {
            crate::cat::Mode::Lsb => Mode::Lsb,
            crate::cat::Mode::Usb => Mode::Usb,
        },
        ..Settings::default()
    };
    if !Receiver::default().prepare(settings) {
        return None;
    }
    Some((settings, sequence))
}

/// Fold one flash slot into the newest validated Lionel or legacy record.
/// The slot remains associated with its origin so saving always targets the
/// other sector, including the first save after legacy migration.
pub fn consider_slot(
    newest: Option<(Settings, u32, u32, bool)>,
    page: &[u8; PAGE],
    commit: &[u8; PAGE],
    slot: u32,
) -> Option<(Settings, u32, u32, bool)> {
    let decoded = decode(page, commit).or_else(|| import_astra(page, commit));
    if let Some((settings, sequence)) = decoded
        && newest
            .is_none_or(|(_, old_sequence, _, _)| crate::persistence::newer(sequence, old_sequence))
    {
        let current = &page[..4] == b"LNV6" && page[36..40] == settings.steps[1].to_le_bytes();
        Some((settings, sequence, slot, current))
    } else {
        newest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drm_favorites_share_the_journal_and_legacy_records_start_empty() {
        let settings = Settings::default();
        let mut favorites = EMPTY_FAVORITES;
        favorites[0] = Favorite::new(15_400_000, false, "Radio Romania");
        favorites[1] = Favorite { wide: true, ..Favorite::new(1_368_000, false, "NEWS ON AIR") };
        favorites[7] = Favorite::new(99_100_000, true, "Mode E station");
        let mut page = record_with_favorites(settings, 25, &favorites);
        assert_eq!(decode(&page, &commit_page(&page)), Some((settings, 25)));
        assert_eq!(decode_favorites(&page), favorites);
        page[82..252].fill(0xff);
        let crc = crc32(&page[..252]);
        page[252..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(decode(&page, &commit_page(&page)).unwrap().0, Settings::default());
        assert_eq!(decode_favorites(&page), EMPTY_FAVORITES);
    }

    #[test]
    fn three_antenna_gain_banks_and_lf_matching_survive_flash() {
        let mut settings=Settings::default();
        for (i,gain) in settings.gain_profiles.iter_mut().enumerate() {*gain=GainProfile{rf:(4+i*3) as u8,if_code:(8+i*4) as u8,rf_auto:i==1,if_auto:i==2};}
        settings.lf_attenuator=7;settings.lf_capacitor=4095;
        let page=record(settings,77);let (mut loaded,_)=decode(&page,&commit_page(&page)).unwrap();
        assert_eq!(loaded,settings);
        for (input,index) in [(2,0),(3,1),(1,2)] {
            loaded.rf_input=input;assert_eq!(loaded.gain(),&settings.gain_profiles[index]);
            assert_eq!(loaded.controls().if_gain,settings.gain_profiles[index].if_code);
        }
        let mut legacy=page;legacy[67]=0xff;let crc=crc32(&legacy[..252]);legacy[252..].copy_from_slice(&crc.to_le_bytes());
        let (migrated,_)=decode(&legacy,&commit_page(&legacy)).unwrap();
        assert_eq!(migrated.gain_profiles[0],migrated.gain_profiles[1]);
        assert_eq!(migrated.lf_attenuator,15);assert_eq!(migrated.lf_capacitor,0);
        for (offset,value) in [(68,39),(74,16),(69,32),(70,4),(77,16),(79,0x10)] {
            let mut invalid=page;invalid[offset]=value;let crc=crc32(&invalid[..252]);invalid[252..].copy_from_slice(&crc.to_le_bytes());
            assert!(decode(&invalid,&commit_page(&invalid)).is_none(),"bad field {}",offset);
        }
    }

    #[test]
    fn journal_reclaims_only_the_other_sector_and_consumes_torn_pairs() {
        assert_eq!(write_plan(Some(3),0xffff & !(1<<3)),WritePlan{index:0,erase_sector:None});
        assert_eq!(write_plan(Some(7),0xff00),WritePlan{index:8,erase_sector:None});
        assert_eq!(write_plan(Some(15),0),WritePlan{index:0,erase_sector:Some(0)});
        assert_eq!(write_plan(Some(0),0),WritePlan{index:8,erase_sector:Some(1)});
        // A torn pair is nonblank even when its commit marker is invalid.
        let page=record(Settings::default(),1);let committed=commit_page(&page);
        assert!(decode(&page,&[0xff;PAGE]).is_none());
        assert!(decode(&page,&committed).is_some());
        assert_eq!(write_plan(Some(0),0xfffc).index,2);
    }

    #[test]
    fn journal_wrap_and_torn_newer_record_preserve_auto_rotation() {
        let settings=Settings{rotation:4,..Settings::default()};
        let old=record(settings,u32::MAX);
        let newer=record(settings,0);
        let latest=consider_slot(None,&old,&commit_page(&old),15);
        assert_eq!(consider_slot(latest,&newer,&[0xff;PAGE],0),latest);
        let final_record=consider_slot(latest,&newer,&commit_page(&newer),0).unwrap();
        assert_eq!(final_record,(settings,0,0,true));
        assert_eq!(final_record.0.rotation,4);
    }

    #[test]
    fn wfm_step_and_disabled_squelch_roundtrip_with_legacy_defaults() {
        let settings=Settings {wfm_step:100_000,squelch:[37;6],squelch_enabled:[false;6],..Settings::default()};
        let mut page=record(settings,5);
        assert_eq!(decode(&page,&commit_page(&page)),Some((settings,5)));
        page[57]=0xff;page[58]=0xff;page[59]=0xff;
        let crc=crc32(&page[..252]);page[252..].copy_from_slice(&crc.to_le_bytes());
        let (old,_) = decode(&page,&commit_page(&page)).unwrap();
        assert_eq!(old.wfm_step,100_000);assert!(old.squelch_is_enabled());assert_eq!(old.squelch_level(),37);
    }

    #[test]
    fn each_mode_keeps_its_own_squelch_across_mode_changes_and_flash() {
        let mut settings=Settings::default();
        let modes=[Mode::Lsb,Mode::Usb,Mode::Cw,Mode::Am,Mode::Nfm,Mode::Wfm];
        for (index,mode) in modes.into_iter().enumerate() {
            settings.mode=mode;settings.set_squelch_level((index as u8+1)*10);
            settings.set_squelch_enabled(index%2==0);
        }
        let page=record(settings,77);let (mut loaded,_) = decode(&page,&commit_page(&page)).unwrap();
        for (index,mode) in modes.into_iter().enumerate() {
            loaded.mode=mode;
            assert_eq!(loaded.squelch_level(),(index as u8+1)*10);
            assert_eq!(loaded.squelch_is_enabled(),index%2==0);
        }
    }

    #[test]
    fn audio_agc_preserves_independent_profiles_and_upgrades_old_flags() {
        use AudioAgc::{Fast, Off, Slow};
        let settings = Settings {
            audio_agc: [Fast, Off, Slow, Fast],
            steps: [100, 10, 5_000, 5_000],
            ..Settings::default()
        };
        let mut page = record(settings, 78);
        assert_eq!(decode(&page, &commit_page(&page)), Some((settings, 78)));
        page[81] = 0xff;
        page[40..44].copy_from_slice(&100u32.to_le_bytes());
        page[44..48].copy_from_slice(&100u32.to_le_bytes());
        let crc = crc32(&page[..252]);
        page[252..].copy_from_slice(&crc.to_le_bytes());
        let loaded = decode(&page, &commit_page(&page)).unwrap().0;
        assert_eq!(loaded.audio_agc, [Slow, Off, Fast, Slow]);
        assert_eq!(loaded.steps, [100, 10, 1_000, 1_000]);
        page[80] = 0xff;
        let crc = crc32(&page[..252]);
        page[252..].copy_from_slice(&crc.to_le_bytes());
        let loaded = decode(&page, &commit_page(&page)).unwrap().0;
        assert_eq!(loaded, Settings::default());
    }

    #[test]
    fn record_rejects_interrupted_and_corrupt_writes() {
        let mut settings = Settings::default();
        settings.frequency = 7_074_000;
        settings.mode = Mode::Cw;
        let mut page = record(settings, 42);
        let commit = commit_page(&page);
        assert_eq!(decode(&page, &commit), Some((settings, 42)));
        assert_eq!(decode(&page, &[0xff; PAGE]), None);
        page[8] ^= 1;
        assert_eq!(decode(&page, &commit), None);
    }

    #[test]
    fn step_groups_survive_save_and_legacy_records_migrate() {
        let settings = Settings {
            mode: Mode::Cw,
            steps: [10_000, 100, 10_000, 1_000],
            ..Settings::default()
        };
        let page = record(settings, 5);
        assert_eq!(decode(&page, &commit_page(&page)), Some((settings, 5)));
        for cw_step in [10_000, 100_000] {
            let previous = Settings { steps: [10_000, cw_step, 10_000, 1_000], ..settings };
            let page = record(previous, 6);
            let slot = consider_slot(None, &page, &commit_page(&page), 0).unwrap();
            assert_eq!(slot.0.steps, [10_000, 1_000, 10_000, 1_000]);
            assert!(!slot.3);
        }
        let mut old = page;
        old[..4].copy_from_slice(b"LNV1");
        old[20..24].copy_from_slice(&10_000_u32.to_le_bytes());
        old[36..48].fill(0xff);
        let crc = crc32(&old[..252]);
        old[252..].copy_from_slice(&crc.to_le_bytes());
        let commit = commit_page(&old);
        let (migrated, seq) = decode(&old, &commit).unwrap();
        assert_eq!(seq, 5);
        assert_eq!(migrated.steps, [100, 1_000, 1_000, 1_000]);
        assert!(!consider_slot(None, &old, &commit, 0).unwrap().3);
    }

    #[test]
    fn rotation_persists_and_older_records_default_to_normal() {
        let s = Settings {
            rotation: 2,
            ..Settings::default()
        };
        let page = record(s, 7);
        assert_eq!(decode(&page, &commit_page(&page)), Some((s, 7)));
        let mut old = page;
        old[..4].copy_from_slice(b"LNV2");
        old[48] = 0xff;
        let crc = crc32(&old[..252]);
        old[252..].copy_from_slice(&crc.to_le_bytes());
        let commit = commit_page(&old);
        assert!(decode(&old, &commit).unwrap().0.rotation == 0);
        assert!(!consider_slot(None, &old, &commit, 0).unwrap().3);
    }

    #[test]
    fn all_themes_round_trip_and_invalid_codes_are_rejected() {
        for theme in 0..5 {
            let settings = Settings {
                theme,
                ..Settings::default()
            };
            let page = record(settings, 12);
            assert_eq!(decode(&page, &commit_page(&page)), Some((settings, 12)));
        }
        let settings = Settings {
            theme: 5,
            ..Settings::default()
        };
        let page = record(settings, 12);
        assert_eq!(decode(&page, &commit_page(&page)), None);
        let mut legacy = record(Settings::default(), 7);
        legacy[..4].copy_from_slice(b"LNV3");
        legacy[49] = 0xff;
        let crc = crc32(&legacy[..252]);
        legacy[252..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(decode(&legacy, &commit_page(&legacy)).unwrap().0.theme, 0);
    }

    #[test]
    fn rotation_and_gain_settings_migrate_and_round_trip() {
        let s = Settings {
            rotation: 3,
            rf_input: 3,
            gain_profiles:[GainProfile{rf:12,if_code:8,rf_auto:false,if_auto:false},GainProfile{rf:12,if_code:8,rf_auto:false,if_auto:false},GainProfile{rf:4,if_code:8,rf_auto:false,if_auto:false}],
            ..Settings::default()
        };
        let page = record(s, 19);
        assert_eq!(decode(&page, &commit_page(&page)), Some((s, 19)));
        let mut old = page;
        old[..4].copy_from_slice(b"LNV5");
        old[48] = 1;
        let crc = crc32(&old[..252]);
        old[252..].copy_from_slice(&crc.to_le_bytes());
        let migrated = decode(&old, &commit_page(&old)).unwrap().0;
        assert_eq!(migrated.rotation, 2);
        assert_eq!(migrated.rf_input, 3);
        assert_eq!(migrated.gain().rf, 12);
    }

    #[test]
    fn interrupted_migration_always_preserves_a_committed_slot() {
        let old = crate::astra::Settings {
            dial: 7_074_000,
            ..crate::astra::Settings::default()
        };
        let old_page = crate::persistence::record(old, u32::MAX);
        let old_commit = commit_page(&old_page);
        let (mut next, _) = import_astra(&old_page, &old_commit).unwrap();
        next.frequency = 14_200_000;
        let new_page = record(next, 0);
        let new_commit = commit_page(&new_page);
        let erased = [0xff; PAGE];
        let choose = |page: &[u8; PAGE], commit: &[u8; PAGE]| {
            let first = consider_slot(None, &old_page, &old_commit, 0);
            consider_slot(first, page, commit, 1).unwrap()
        };
        // Every byte boundary of an interrupted data-page program retains
        // the previous committed record, including an erased destination.
        for end in 0..=PAGE {
            let mut partial = erased;
            partial[..end].copy_from_slice(&new_page[..end]);
            let (_, sequence, slot, lionel) = choose(&partial, &erased);
            assert_eq!((sequence, slot, lionel), (u32::MAX, 0, false));
        }
        // A commit is valid as soon as its complete eight meaningful bytes
        // have been written; remaining erased bytes are intentionally 0xff.
        for end in 0..=PAGE {
            let mut partial = erased;
            partial[..end].copy_from_slice(&new_commit[..end]);
            let (selected, sequence, slot, lionel) = choose(&new_page, &partial);
            if partial == new_commit {
                assert_eq!((selected, sequence, slot, lionel), (next, 0, 1, true));
            } else {
                assert_eq!((sequence, slot, lionel), (u32::MAX, 0, false));
            }
        }
    }

    #[test]
    fn imports_valid_astra_settings_without_unrelated_fields() {
        let old = crate::astra::Settings {
            dial: 7_074_000,
            mode: crate::cat::Mode::Lsb,
            ..crate::astra::Settings::default()
        };
        let page = crate::persistence::record(old, 9);
        let (settings, seq) = import_astra(&page, &commit_page(&page)).unwrap();
        assert_eq!(seq, 9);
        assert_eq!(settings.frequency, 7_074_000);
        assert_eq!(settings.mode, Mode::Lsb);
    }
}
