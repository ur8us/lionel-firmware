use astra918_firmware::{lionel::{Mode,Receiver,Settings},lionel_persistence as nv,lionel_ui::{Panel,Screen},persistence::commit_page};

fn tap(panel:&mut Panel,settings:Settings,x:u16,y:u16)->Settings {
    panel.down(x,y);let next=panel.up(x,y,settings).unwrap_or(settings);
    assert!(Receiver::default().prepare(next),"invalid setting from {:?}",panel.screen);
    next
}
fn choose(panel:&mut Panel,settings:Settings,index:usize)->Settings {
    tap(panel,settings,158+(index%3) as u16*171,40+(index/3) as u16*86)
}

#[test]
fn every_settings_entry_choice_and_back_path() {
    let initial=Settings::default();let mut count=0;
    let mut more=Panel::default();more.screen=Screen::More;
    choose(&mut more,initial,0);
    assert_eq!(more.screen,Screen::Settings);tap(&mut more,initial,50,140);assert_eq!(more.screen,Screen::More);count+=1;
    for (parent,children) in [
        (Screen::Settings,&[Screen::Filter,Screen::Brightness,Screen::Time,Screen::Rotation,Screen::Theme,Screen::SettingsMore][..]),
        (Screen::SettingsMore,&[Screen::Deemphasis,Screen::RfInput,Screen::DeviceInfo,Screen::CwPitch,Screen::LfAntenna][..]),
    ] {
        for (index,child) in children.iter().copied().enumerate() {
            let mut p=Panel::default();p.screen=parent;
            choose(&mut p,initial,index);assert_eq!(p.screen,child);count+=1;
            tap(&mut p,initial,50,140);assert_eq!(p.screen,parent);
        }
    }
    for (screen,choices,back) in [
        (Screen::Brightness,3,Screen::Settings),(Screen::Rotation,5,Screen::Settings),
        (Screen::Theme,5,Screen::Settings),(Screen::RfInput,4,Screen::SettingsMore),
        (Screen::Deemphasis,2,Screen::SettingsMore),
        (Screen::CwPitch,5,Screen::SettingsMore),(Screen::Mode,6,Screen::Home),
    ] {
        for index in 0..choices {
            let mut p=Panel::default();p.screen=screen;let next=choose(&mut p,initial,index);
            assert_eq!(p.screen,back,"{:?} choice {}",screen,index);
            match screen {
                Screen::Brightness=>assert_eq!(next.brightness,[35,65,100][index]),
                Screen::Rotation=>assert_eq!(next.rotation,index as u8),
                Screen::Theme=>assert_eq!(next.theme,index as u8),
                Screen::RfInput=>assert_eq!(next.rf_input,[2,1,3,0][index]),
                Screen::Deemphasis=>assert_eq!(next.wfm_deemphasis_us,[50,75][index]),
                Screen::CwPitch=>assert_eq!(next.cw_pitch,[500,600,700,850,900][index]),
                Screen::Mode=>assert_eq!(next.mode.index(),index),
                _=>unreachable!(),
            }
            let page=nv::record(next,1);assert_eq!(nv::decode(&page,&commit_page(&page)),Some((next,1)));count+=1;
        }
    }
    for mode in [Mode::Lsb,Mode::Usb,Mode::Cw,Mode::Am,Mode::Nfm,Mode::Wfm] {
        for (index,&filter) in mode.filters().iter().enumerate() {
            let mut p=Panel::default();p.screen=Screen::Filter;
            let next=choose(&mut p,Settings{mode,..initial},index);
            assert_eq!(next.filter(),filter);assert_eq!(p.screen,Screen::Settings);count+=1;
        }
    }
    for index in 0..5 {
        let mut p=Panel::default();p.screen=Screen::Time;choose(&mut p,initial,index);
        assert!(p.take_time_action().is_some());assert_eq!(p.screen,Screen::Time);count+=1;
    }
    let cw = Settings { mode: Mode::Cw, ..initial };
    for portrait in [false, true] {
        for (index, expected) in [10, 100, 1_000].into_iter().enumerate() {
            let mut panel = Panel::default();
            tap(&mut panel, cw, 180, 140);
            assert_eq!(panel.screen, Screen::Step);
            let next = if portrait {
                let logical = astra918_firmware::lionel_portrait::logical;
                let (x, y) = logical(Screen::Step, 86, 90 + index as u16 * 80).unwrap();
                tap(&mut panel, cw, x, y)
            } else {
                choose(&mut panel, cw, index)
            };
            assert_eq!(next.tuning_step(), expected);
            assert_eq!(panel.screen, Screen::Home);
            count += 1;
        }
    }
    for index in 3..6 {
        let mut panel = Panel::default();
        panel.screen = Screen::Step;
        assert_eq!(choose(&mut panel, cw, index), cw);
        assert_eq!(panel.screen, Screen::Step);
    }
    println!("Audited {} settings navigation/choice actions and their return paths",count);
}

#[test]
fn gain_sliders_buttons_and_lf_matching_keep_independent_banks() {
    let mut settings=Settings::default();
    for (input,index,rfmax) in [(2,0,38),(3,1,38),(1,2,15)] {
        settings.rf_input=input;let before=settings;
        let mut p=Panel::default();p.screen=Screen::Gain;
        settings=tap(&mut p,settings,304,57);assert_eq!(settings.gain().rf,0);assert!(!settings.gain().rf_auto);
        settings=tap(&mut p,settings,624,57);assert_eq!(settings.gain().rf,rfmax);
        settings=tap(&mut p,settings,304,143);assert_eq!(settings.gain().if_code,0);assert!(!settings.gain().if_auto);
        settings=tap(&mut p,settings,624,143);assert_eq!(settings.gain().if_code,31);
        settings=choose(&mut p,settings,0);assert!(settings.gain().rf_auto);
        // IF toggle is the lower left control, not the former grid position.
        settings=tap(&mut p,settings,200,130);assert!(settings.gain().if_auto);
        for other in 0..3 {if other!=index {assert_eq!(settings.gain_profiles[other],before.gain_profiles[other]);}}
    }
    let mut p=Panel::default();p.screen=Screen::LfAntenna;
    settings=tap(&mut p,settings,304,57);assert_eq!(settings.lf_attenuator,0);assert!(!settings.gain_profiles[2].rf_auto);
    settings=tap(&mut p,settings,624,57);assert_eq!(settings.lf_attenuator,15);
    settings=tap(&mut p,settings,304,143);assert_eq!(settings.lf_capacitor,0);
    settings=tap(&mut p,settings,624,143);assert_eq!(settings.lf_capacitor,4095);
    let page=nv::record(settings,77);assert_eq!(nv::decode(&page,&commit_page(&page)),Some((settings,77)));
}

#[test]
fn fast_two_then_four_in_every_physical_orientation() {
    use astra918_firmware::lionel_touch::{Point,SingleTouch,Tracker};
    for rotation in 0..4 {
        let settings=Settings{rotation,..Default::default()};
        let mut panel=Panel::default();panel.screen=Screen::Frequency;panel.orientation=rotation;
        let mut touch=SingleTouch::default();let mut tracker=Tracker::default();
        let raw=|digit| {
            let (x,y)=if rotation%2==0 {if digit==2 {(170,130)} else {(255,130)}}
                else if digit==2 {(85,190)} else {(28,310)};
            let (x,y)=match rotation {0=>(x,y),1=>(639-y,x),2=>(639-x,171-y),_=>(y,171-x)};
            Point{x,y}
        };
        // A DOWN and a delayed UP alone are rejected as possible hover.
        // Confirm both real taps with a MOVE scan and the required dwell.
        for (digit, time, confirmed) in [(2, 0, false), (2, 100_000, true), (4, 155_000, true)] {
            let mut frame = [0; 32];
            let Point {x, y} = raw(digit);
            let [high, low] = (x + 1).to_be_bytes();
            frame[1] = 1;
            frame[2] = high;
            frame[3] = low;
            frame[5] = y as u8;
            assert!(touch.contacts(Some(&frame), Some(time), time).is_empty());
            if confirmed {
                frame[2] = high | 0x80;
                assert!(touch.contacts(Some(&frame), Some(time + 25_000), time + 25_000).is_empty());
            }
            frame[2] = high | 0x40;
            let at = time + if confirmed { 50_000 } else { 40_000 };
            for (_, contact) in touch.contacts(Some(&frame), Some(at), at) {
                tracker.update(&mut panel, contact, settings);
            }
            if !confirmed { assert!(panel.entry().is_empty()); }
        }
        assert_eq!(panel.entry(),"24","rotation {}",rotation);
    }
}
