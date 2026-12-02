//! The tests screen, drawn in egui, as Ben laid it out (29 Nov: "More images less text
//! and more concentrated text"):
//!
//! ```text
//! ┌──────────────────────────────────────────────────────────────┐
//! │ [ Run all ]  (running) Rung 3 running · 3 of 5 · 4 min · load OK │ status only
//! ├──────────────┬───────────────────┬───────────────────────────┤
//! │ THE RUNGS    │ ITS STEPS         │ RESULT | BEFORE | CAR ... │ small tabs
//! │ (pass) 1 ... │ (pass) 1 speed up │ the one you picked: its   │
//! │ (now)  3 ... │ (now)  2 hold     │ graph(s) and 2-3 short    │
//! │ 5 6 8 9 S    │                   │ lines, each with its mark │
//! ├──────────────┴───────────────────┴───────────────────────────┤
//! │ messages: one line each, newest at the bottom                │
//! └──────────────────────────────────────────────────────────────┘
//! ```
//!
//! The rungs go in number order, 1 at the top. The one running is ringed and says NOW;
//! the selection follows it until a person clicks a rung or a step (then "Follow the run"
//! brings it back). Each mark is a shape drawn here, not a font's emoji: a tick, a cross, a
//! play arrow, an empty ring, a bar. What each part says is `ladder-core`'s, and every number
//! is the tool's.
//!
//! The car's side (tab CAR) has words and a Copy button, and nothing that runs. The one
//! switch that moves anything is "The simulated car" (tab BEFORE YOU START): Ravensim's
//! jacks, on only while a simulator runs on this computer.

use bevy_egui::egui;
use ladder_core::{
    report::tick_label,
    screen::{self, car_mark, rung_mark, status_line},
    session::Notice,
    show::{check_words, CAR_RULE},
    Answer, AnswerGraph, CarSide, Cell, Faults, Fit, Graph, Jacks, Ladder, Lines, Mark, Outcome,
    Place, Report, RunButton, Rung, Session, Side, SingleTest, Source, State, Status, StepRow,
    Watch, WatchButton, Which,
};

const GREEN: egui::Color32 = egui::Color32::from_rgb(45, 210, 110);
const RED: egui::Color32 = egui::Color32::from_rgb(240, 85, 85);
const AMBER: egui::Color32 = egui::Color32::from_rgb(240, 190, 70);
/// Running now: blue, apart from the results' green, red and amber.
const BLUE: egui::Color32 = egui::Color32::from_rgb(0x39, 0x87, 0xe5);
const GREY: egui::Color32 = egui::Color32::from_gray(165);
/// A shut rung, a step not run: darker than the words.
const SHUT: egui::Color32 = egui::Color32::from_gray(95);
const DARK: egui::Color32 = egui::Color32::from_gray(12);
const BRIGHT: egui::Color32 = egui::Color32::from_gray(235);
/// The row picked, behind its words.
const PICKED: egui::Color32 = egui::Color32::from_rgb(38, 52, 74);
const HOVERED: egui::Color32 = egui::Color32::from_gray(38);
/// The graph's two lines: the first two hues of the charts' dark palette (orange, blue).
/// They differ by their dashes too, and the legend says which is which in words.
const COMMANDED: egui::Color32 = egui::Color32::from_rgb(0xd9, 0x59, 0x26);
const MEASURED: egui::Color32 = egui::Color32::from_rgb(0x39, 0x87, 0xe5);
/// The graph's grid and axes: there, but behind the lines.
const GRID: egui::Color32 = egui::Color32::from_gray(52);
/// The longest "what happened" a table row shows; the rest is in the hover.
const DETAIL_CHARS: usize = 60;
/// A row of the rungs' and steps' columns, and its icon.
const ROW_HEIGHT: f32 = 44.0;
const ICON: f32 = 28.0;
/// The numbers a step shows under its graph; the rest are folded.
const STEP_NUMBERS: usize = 3;

/// What a press asks for; done after the frame's drawing, when nothing is borrowed.
enum Action {
    Pick(String),
    PickStep(String),
    Follow,
    Run,
    RunAll,
    Stop,
    Record,
    Jacks,
    RunTest(String),
    RunCheck(String),
    OpenReport,
    Watch(Watch),
    Show(Which),
}

/// The right column's small tabs: the result first; the rest moved off the main screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Tab {
    #[default]
    Result,
    BeforeYouStart,
    Car,
    ByHand,
    Research,
}

impl Tab {
    const ALL: [Self; 5] = [
        Self::Result,
        Self::BeforeYouStart,
        Self::Car,
        Self::ByHand,
        Self::Research,
    ];

    fn words(self) -> &'static str {
        match self {
            Self::Result => "RESULT",
            Self::BeforeYouStart => "BEFORE YOU START",
            Self::Car => "ON THE CAR",
            Self::ByHand => "BY HAND",
            Self::Research => "RESEARCH",
        }
    }
}

/// Big, plain words: the docs' rule for a dyslexic reader holds on screens too.
pub fn style(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.override_text_color = Some(BRIGHT);
    ctx.set_visuals(visuals);
    ctx.all_styles_mut(|style| {
        for (text, size) in [
            (egui::TextStyle::Body, 18.0),
            (egui::TextStyle::Button, 18.0),
            (egui::TextStyle::Monospace, 15.0),
            (egui::TextStyle::Heading, 24.0),
            (egui::TextStyle::Small, 14.0),
        ] {
            if let Some(font) = style.text_styles.get_mut(&text) {
                font.size = size;
            }
        }
        style.spacing.item_spacing = egui::vec2(10.0, 8.0);
        style.spacing.button_padding = egui::vec2(12.0, 6.0);
    });
}

/// One frame of the whole window.
pub fn window(ctx: &egui::Context, session: &mut Session) {
    let mut actions = Vec::new();
    let ladder = session.ladder().cloned();
    let chosen = session.selected().cloned();
    let tab_id = egui::Id::new("ladder_window_tab");
    let mut tab = ctx.data_mut(|d| *d.get_temp_mut_or_default::<Tab>(tab_id));
    let mut root = egui::Ui::new(
        ctx.clone(),
        "ladder_window".into(),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );
    egui::Panel::top("status").show(&mut root, |ui| status_bar(ui, session, &mut actions));
    egui::Panel::bottom("messages")
        .default_size(150.0)
        .resizable(true)
        .show(&mut root, |ui| messages(ui, session));
    egui::Panel::left("rungs")
        .default_size(330.0)
        .resizable(true)
        .show(&mut root, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("rungs")
                .show(ui, |ui| match &ladder {
                    Some(ladder) => rungs(ui, session, ladder, chosen.as_ref(), &mut actions),
                    None => {
                        ui.label("Reading the ladder...");
                    }
                });
        });
    egui::Panel::left("steps")
        .default_size(330.0)
        .resizable(true)
        .show(&mut root, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("steps-column")
                .show(ui, |ui| {
                    if let Some(rung) = &chosen {
                        steps(ui, session, rung, &mut actions);
                    }
                });
        });
    egui::CentralPanel::default().show(&mut root, |ui| {
        tabs(ui, &mut tab);
        ui.separator();
        egui::ScrollArea::both()
            .id_salt("right")
            .auto_shrink([false, false])
            .show(ui, |ui| match (tab, &chosen) {
                (Tab::Result, Some(rung)) => picked(ui, session, rung, &mut actions),
                (Tab::Result, None) => {
                    ui.label("Pick a rung on the left.");
                }
                (Tab::BeforeYouStart, _) => {
                    if let Some(ladder) = &ladder {
                        before_you_start(ui, session, ladder, &mut actions);
                    }
                    ui.add_space(16.0);
                    jacks(ui, session, &mut actions);
                }
                (Tab::Car, Some(rung)) => car(ui, rung),
                (Tab::ByHand, Some(rung)) => {
                    ui.heading(format!("Write down a result by hand: rung {}", rung.number));
                    record_form(ui, session, rung, &mut actions);
                }
                (Tab::Car | Tab::ByHand, None) => {
                    ui.label("Pick a rung on the left.");
                }
                (Tab::Research, _) => research(ui, session, &mut actions),
            });
    });
    ctx.data_mut(|d| d.insert_temp(tab_id, tab));
    for action in actions {
        match action {
            Action::Pick(id) => session.pick_rung(&id),
            Action::PickStep(name) => session.pick_step(&name),
            Action::Follow => session.follow_again(),
            Action::Run => session.press_run(),
            Action::RunAll => session.press_run_all(),
            Action::Stop => session.press_stop(),
            Action::Record => session.press_record(),
            Action::Jacks => session.press_jacks(),
            Action::RunTest(name) => session.press_run_test(&name),
            Action::RunCheck(id) => session.press_run_check(&id),
            Action::OpenReport => session.press_open_report(),
            Action::Watch(watch) => session.press_watch(watch),
            Action::Show(which) => session.show(which),
        }
    }
}

// ---- the marks -------------------------------------------------------------------------

fn colour(mark: Mark) -> egui::Color32 {
    match mark {
        Mark::Pass => GREEN,
        Mark::Fail => RED,
        Mark::Busy => AMBER,
        Mark::Running => BLUE,
        Mark::Done => GREY,
        Mark::NotRun | Mark::NotBuilt => GREY,
        Mark::Shut => SHUT,
    }
}

/// One mark, drawn: each its own shape, so colour is never the only signal.
fn paint_mark(painter: &egui::Painter, centre: egui::Pos2, size: f32, mark: Mark) {
    let r = size / 2.0;
    let thick = (size / 9.0).max(2.0);
    let ink = egui::Stroke::new(thick, DARK);
    let fill = colour(mark);
    let at = |x: f32, y: f32| centre + egui::vec2(x * r, y * r);
    match mark {
        Mark::Pass | Mark::Done => {
            painter.circle_filled(centre, r, fill);
            painter.line_segment([at(-0.5, 0.02), at(-0.12, 0.4)], ink);
            painter.line_segment([at(-0.12, 0.4), at(0.52, -0.38)], ink);
        }
        Mark::Fail => {
            painter.circle_filled(centre, r, fill);
            painter.line_segment([at(-0.4, -0.4), at(0.4, 0.4)], ink);
            painter.line_segment([at(-0.4, 0.4), at(0.4, -0.4)], ink);
        }
        Mark::Busy => {
            // A warning triangle with "!": a fail, but the computer's, not the car's.
            let points = vec![at(0.0, -0.95), at(0.98, 0.8), at(-0.98, 0.8)];
            painter.add(egui::Shape::convex_polygon(
                points,
                fill,
                egui::Stroke::NONE,
            ));
            painter.line_segment([at(0.0, -0.4), at(0.0, 0.25)], ink);
            painter.circle_filled(at(0.0, 0.52), thick * 0.6, DARK);
        }
        Mark::Running => {
            painter.circle_filled(centre, r, fill);
            let points = vec![at(-0.3, -0.48), at(0.52, 0.0), at(-0.3, 0.48)];
            painter.add(egui::Shape::convex_polygon(
                points,
                BRIGHT,
                egui::Stroke::NONE,
            ));
        }
        Mark::NotRun => {
            painter.circle_stroke(centre, r - thick / 2.0, egui::Stroke::new(thick, fill));
        }
        Mark::Shut => {
            painter.circle_filled(centre, r, fill);
            painter.line_segment(
                [at(-0.5, 0.0), at(0.5, 0.0)],
                egui::Stroke::new(thick * 1.3, BRIGHT),
            );
        }
        Mark::NotBuilt => {
            painter.circle_stroke(
                centre,
                r - thick / 2.0,
                egui::Stroke::new(thick / 2.0, SHUT),
            );
        }
    }
}

/// A mark on its own, with its word in the hover.
fn mark(ui: &mut egui::Ui, mark: Mark, size: f32) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(egui::vec2(size, size), egui::Sense::hover());
    paint_mark(ui.painter(), rect.center(), size, mark);
    response.on_hover_text(mark.word())
}

/// A mark and its words on one line: `(tick) within 10 %`.
fn marked(ui: &mut egui::Ui, which: Mark, words: &str) {
    ui.horizontal_top(|ui| {
        mark(ui, which, 22.0);
        ui.add(egui::Label::new(egui::RichText::new(words).size(18.0)).wrap());
    });
}

/// One row of the rungs' or the steps' column: its mark, its number, its words; ringed
/// and saying NOW when it runs, filled when it is picked. Returns whether it was clicked.
#[allow(clippy::too_many_arguments)]
fn row(
    ui: &mut egui::Ui,
    which: Mark,
    number: &str,
    words: &str,
    picked: bool,
    now: bool,
    beside: Option<Mark>,
    hover: &str,
) -> bool {
    let width = ui.available_width().max(160.0);
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(width, ROW_HEIGHT), egui::Sense::click());
    let painter = ui.painter();
    let fill = if picked {
        PICKED
    } else if response.hovered() {
        HOVERED
    } else {
        egui::Color32::TRANSPARENT
    };
    painter.rect_filled(rect, 6.0, fill);
    if now {
        painter.rect_stroke(
            rect.shrink(1.0),
            6.0,
            egui::Stroke::new(2.5, BLUE),
            egui::StrokeKind::Inside,
        );
    }
    let left = rect.left() + 10.0;
    paint_mark(
        painter,
        egui::pos2(left + ICON / 2.0, rect.center().y),
        ICON,
        which,
    );
    let text_colour = match which {
        Mark::NotBuilt | Mark::Shut => GREY,
        _ => BRIGHT,
    };
    let number_x = left + ICON + 12.0;
    painter.text(
        egui::pos2(number_x, rect.center().y),
        egui::Align2::LEFT_CENTER,
        number,
        egui::FontId::proportional(22.0),
        text_colour,
    );
    let mut right = rect.right() - 10.0;
    if now {
        let tag = egui::Rect::from_min_size(
            egui::pos2(right - 54.0, rect.center().y - 12.0),
            egui::vec2(54.0, 24.0),
        );
        painter.rect_filled(tag, 4.0, BLUE);
        painter.text(
            tag.center(),
            egui::Align2::CENTER_CENTER,
            "NOW",
            egui::FontId::proportional(16.0),
            BRIGHT,
        );
        right = tag.left() - 8.0;
    }
    if let Some(car) = beside {
        let at = egui::pos2(right - 9.0, rect.center().y);
        paint_mark(painter, at, 18.0, car);
        right -= 26.0;
    }
    let words_x = number_x + 30.0;
    let room = (right - words_x).max(20.0);
    let galley = painter.layout(
        words.to_owned(),
        egui::FontId::proportional(19.0),
        text_colour,
        room,
    );
    let top = rect.center().y - galley.size().y.min(ROW_HEIGHT) / 2.0;
    painter
        .with_clip_rect(rect)
        .galley(egui::pos2(words_x, top), galley, text_colour);
    response.on_hover_text(hover).clicked()
}

fn heading_small(ui: &mut egui::Ui, words: &str) {
    ui.label(egui::RichText::new(words).strong().size(15.0).color(GREY));
}

// ---- the top: Run all, and where we are ------------------------------------------------

fn status_bar(ui: &mut egui::Ui, session: &Session, actions: &mut Vec<Action>) {
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        match session.running() {
            Some(running) => {
                let words = if running.stop_asked {
                    "■  Stop harder (kill)"
                } else {
                    "■  Stop"
                };
                let stop = egui::Button::new(egui::RichText::new(words).strong().size(20.0))
                    .fill(RED.gamma_multiply(0.6));
                if ui.add(stop).clicked() {
                    actions.push(Action::Stop);
                }
            }
            None => {
                let button = session.all_button();
                let hover = match &button {
                    RunButton::Off(why) => format!("Off: {why}"),
                    RunButton::Ready(command) => format!(
                        "It runs: {} (pixi run ladder all --sim): every built rung, in the \
                         simulator open here, or the dry run's, opened with its picture",
                        command.line()
                    ),
                };
                let run = egui::Button::new(egui::RichText::new("▶  Run all").strong().size(20.0));
                if ui
                    .add_enabled(matches!(button, RunButton::Ready(_)), run)
                    .on_hover_text(&hover)
                    .on_disabled_hover_text(&hover)
                    .clicked()
                {
                    actions.push(Action::RunAll);
                }
            }
        }
        ui.add_space(12.0);
        let line = status_line(session);
        mark(ui, line.mark, 26.0);
        ui.label(
            egui::RichText::new(&line.words)
                .strong()
                .size(21.0)
                .color(match line.mark {
                    Mark::Running => BRIGHT,
                    other => colour(other),
                }),
        );
        if let Some((words, busy)) = &line.load {
            ui.label(egui::RichText::new("·").size(21.0).color(GREY));
            ui.label(
                egui::RichText::new(words)
                    .strong()
                    .size(21.0)
                    .color(if *busy { AMBER } else { GREEN }),
            );
        }
        if session.running().is_none() {
            if let Some(notice) = session.last_run() {
                ui.add_space(8.0);
                said(ui, notice, "DONE", "NOT PASSED");
            }
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if *session.source() == Source::Pretend {
                pill(ui, "PRETEND DATA", AMBER, DARK)
                    .on_hover_text("Sample data: nothing runs, nothing is recorded");
            }
            let lost = !session.following() && session.now_running().is_some();
            if lost
                && ui
                    .button("Follow the run")
                    .on_hover_text("Show the rung and step running now")
                    .clicked()
            {
                actions.push(Action::Follow);
            }
        });
    });
    if let Some(problem) = session.problem() {
        ui.label(
            egui::RichText::new(format!(
                "PROBLEM: {problem}. The ladder shown is the last one read."
            ))
            .strong()
            .color(RED),
        );
    }
    ui.add_space(2.0);
}

fn pill(
    ui: &mut egui::Ui,
    words: &str,
    fill: egui::Color32,
    text: egui::Color32,
) -> egui::Response {
    egui::Frame::new()
        .fill(fill)
        .corner_radius(4.0)
        .inner_margin(egui::vec2(10.0, 4.0))
        .show(ui, |ui| {
            ui.label(egui::RichText::new(words).strong().color(text));
        })
        .response
}

// ---- the left: the rungs ---------------------------------------------------------------

/// The rungs in number order, 1 at the top; the ones not built folded into one grey row.
fn rungs(
    ui: &mut egui::Ui,
    session: &Session,
    ladder: &Ladder,
    chosen: Option<&Rung>,
    actions: &mut Vec<Action>,
) {
    heading_small(ui, "THE RUNGS");
    let now = session.now_running().map(|n| n.rung);
    ui.spacing_mut().item_spacing.y = 4.0;
    for rung in ladder.in_order() {
        let running = now == Some(rung.id.as_str());
        let which = rung_mark(rung, running);
        let picked = chosen.is_some_and(|c| c.id == rung.id);
        let car = car_mark(rung);
        let hover = format!(
            "Rung {}: {}\nIn the simulator: {}{}\nThe question: {}",
            rung.number,
            rung.title,
            which.word(),
            car.map_or(String::new(), |m| format!("\nOn the car: {}", m.word())),
            rung.question
        );
        if row(
            ui,
            which,
            &rung.number,
            screen::short(&rung.title),
            picked,
            running,
            car,
            &hover,
        ) {
            actions.push(Action::Pick(rung.id.clone()));
        }
    }
    let waiting: Vec<&Rung> = ladder.not_built().collect();
    if waiting.is_empty() {
        return;
    }
    ui.add_space(6.0);
    let numbers = waiting
        .iter()
        .map(|r| r.number.as_str())
        .collect::<Vec<_>>()
        .join(" ");
    egui::CollapsingHeader::new(
        egui::RichText::new(format!("{numbers} · not built yet")).color(GREY),
    )
    .id_salt("not-built")
    .show(ui, |ui| {
        for rung in waiting {
            let picked = chosen.is_some_and(|c| c.id == rung.id);
            let hover = format!("Not built yet: {}", rung.today);
            if row(
                ui,
                Mark::NotBuilt,
                &rung.number,
                screen::short(&rung.title),
                picked,
                false,
                None,
                &hover,
            ) {
                actions.push(Action::Pick(rung.id.clone()));
            }
        }
    });
}

// ---- the middle: its steps -------------------------------------------------------------

fn steps(ui: &mut egui::Ui, session: &Session, rung: &Rung, actions: &mut Vec<Action>) {
    heading_small(ui, &format!("RUNG {}'S STEPS", rung.number));
    ui.spacing_mut().item_spacing.y = 4.0;
    let now = session.now_running().filter(|n| n.rung == rung.id);
    let whole = rung_mark(rung, now.is_some());
    let on_rung = session.picked_step().is_none();
    let hover = "The whole rung: its answer, its graphs";
    if row(
        ui,
        whole,
        "",
        "The whole rung",
        on_rung,
        now.is_some() && rung.tests.is_empty(),
        None,
        hover,
    ) {
        actions.push(Action::Pick(rung.id.clone()));
    }
    if !rung.built {
        ui.label(egui::RichText::new("Not built yet: it has no steps.").color(GREY));
        return;
    }
    if rung.tests.is_empty() {
        ui.label(egui::RichText::new("One run: no steps of its own.").color(GREY));
        return;
    }
    ui.add_space(4.0);
    for item in screen::steps(rung, session.report(), now.and_then(|n| n.step)) {
        let picked = session.picked_step() == Some(item.test.name.as_str());
        let hover = format!(
            "Step {} of {}: {}\nOn the testing plan: {}\n{}",
            item.index,
            rung.tests.len(),
            item.test.title,
            item.test.number,
            item.mark.word()
        );
        if row(
            ui,
            item.mark,
            &item.index.to_string(),
            screen::short(&item.test.title),
            picked,
            item.now,
            None,
            &hover,
        ) {
            actions.push(Action::PickStep(item.test.name.clone()));
        }
    }
}

// ---- the right: the one you picked -----------------------------------------------------

fn tabs(ui: &mut egui::Ui, tab: &mut Tab) {
    ui.horizontal(|ui| {
        for which in Tab::ALL {
            let words = egui::RichText::new(which.words()).size(15.0).strong();
            if ui.selectable_label(*tab == which, words).clicked() {
                *tab = which;
            }
        }
    });
}

fn picked(ui: &mut egui::Ui, session: &Session, rung: &Rung, actions: &mut Vec<Action>) {
    ui.spacing_mut().item_spacing.y = 6.0;
    let test = session.picked_step().and_then(|name| rung.test(name));
    match test {
        Some(test) => step_view(ui, session, rung, test, actions),
        None => rung_view(ui, session, rung, actions),
    }
}

/// The rung's own result: its mark, a few marked lines, Run, its graphs; more folded.
fn rung_view(ui: &mut egui::Ui, session: &Session, rung: &Rung, actions: &mut Vec<Action>) {
    ui.heading(format!("Rung {} · {}", rung.number, rung.title));
    let now = session.now_running().filter(|n| n.rung == rung.id);
    let which = rung_mark(rung, now.is_some());
    let side = &rung.sim;
    ui.horizontal(|ui| {
        mark(ui, which, 34.0);
        let word = match which {
            Mark::Busy => "FAIL: the computer was busy",
            Mark::Running => "RUNNING NOW",
            Mark::Pass => "PASS",
            Mark::Fail => "FAIL",
            Mark::Shut => "SHUT",
            Mark::NotBuilt => "NOT BUILT YET",
            Mark::NotRun | Mark::Done => "NOT RUN YET",
        };
        ui.label(
            egui::RichText::new(word)
                .strong()
                .size(24.0)
                .color(colour(which)),
        );
        if !side.when.is_empty() {
            ui.label(egui::RichText::new(format!("in the simulator, {}", side.when)).color(GREY));
        }
    });
    ui.add(egui::Label::new(egui::RichText::new(&rung.question).size(19.0)).wrap());
    if !rung.built {
        named(ui, "What exists today", &rung.today);
        return;
    }
    busy_note(ui, side);
    if let Some(now) = now {
        let step = now.step_title.unwrap_or("starting");
        marked(
            ui,
            Mark::Running,
            &format!(
                "Running now: {step}. Watch the car in the simulator's picture; below is \
                 the run before this one."
            ),
        );
    }
    for why in &side.blocked_by {
        marked(ui, Mark::Shut, why);
    }
    let report = session.report();
    let answer = report.and_then(|r| r.answer.as_ref()).filter(|a| a.found);
    if let Some(answer) = answer {
        for graph in &answer.graphs {
            marked(
                ui,
                Mark::of_words(&graph.judged),
                &format!(
                    "{}: {}",
                    screen::short(&graph.title),
                    screen::named_steps(rung, &graph.judged)
                ),
            );
        }
        if let Some(faults) = answer.faults.as_ref().filter(|f| f.missing.is_empty()) {
            let (caught, tried, failed) = faults_caught(faults);
            let which = if failed == 0 { Mark::Pass } else { Mark::Fail };
            let mut words =
                format!("Faults on purpose: {caught} of {tried} tried stopped the car in time");
            let unseen = tried - caught - failed;
            if unseen > 0 {
                words.push_str(&format!(" ({unseen} not shown)"));
            }
            marked(ui, which, &words);
        }
    }
    ui.add_space(4.0);
    ui.horizontal_wrapped(|ui| {
        let button = session.run_button();
        let ready = matches!(button, Some(RunButton::Ready(_)));
        let words = format!("▶  Run rung {}", rung.number);
        let run = egui::Button::new(egui::RichText::new(words).strong().size(19.0));
        if ui
            .add_enabled(ready, run)
            .on_hover_text(format!("In the simulator: {}", rung.sim.command))
            .clicked()
        {
            actions.push(Action::Run);
        }
        if answer.is_some() && ui.button("Open the report").clicked() {
            actions.push(Action::OpenReport);
        }
        if let Some(RunButton::Off(why)) = &button {
            ui.label(egui::RichText::new(format!("Off: {why}")).color(GREY));
        }
        if let Some(notice) = session.opened() {
            said(ui, notice, "Opened", "NOT OPENED");
        }
    });
    match (report, answer) {
        (_, Some(answer)) => answer_graphs(ui, answer),
        (Some(report), None) if !report.found => {
            ui.label(egui::RichText::new(&report.why).color(GREY));
        }
        (None, None) if !rung.tests.is_empty() => {
            ui.label(egui::RichText::new("No run of it yet.").color(GREY));
        }
        _ => {}
    }
    ui.add_space(10.0);
    egui::CollapsingHeader::new("More about this rung")
        .id_salt(("more", &rung.id))
        .show(ui, |ui| more(ui, session, rung, report, actions));
}

/// "The computer was busy": the load watch's words on a run, amber.
fn busy_note(ui: &mut egui::Ui, side: &Side) {
    if side.under_load {
        let peak = side
            .load_peak
            .map_or(String::new(), |peak| format!(" (load peak {peak:.1})"));
        egui::Frame::new()
            .stroke(egui::Stroke::new(2.0, AMBER))
            .corner_radius(5.0)
            .inner_margin(egui::vec2(10.0, 6.0))
            .show(ui, |ui| {
                marked(
                    ui,
                    Mark::Busy,
                    &format!("The computer was busy{peak}: run it again on a quiet computer."),
                );
                if !side.load_note.is_empty() {
                    ui.add(
                        egui::Label::new(egui::RichText::new(&side.load_note).color(GREY)).wrap(),
                    );
                }
            });
    } else if let Some(peak) = side.load_peak {
        ui.label(
            egui::RichText::new(format!("The computer stayed quiet: load peak {peak:.1}."))
                .color(GREY),
        );
    }
}

/// The faults tried: how many stopped the car in time, how many were tried, how many failed.
fn faults_caught(faults: &Faults) -> (usize, usize, usize) {
    let tried: Vec<Mark> = faults
        .rows
        .iter()
        .filter(|r| r.stopped != "not tried")
        .map(|r| fault_mark(&r.stopped))
        .collect();
    let count = |mark: Mark| tried.iter().filter(|&&m| m == mark).count();
    (count(Mark::Pass), tried.len(), count(Mark::Fail))
}

fn fault_mark(stopped: &str) -> Mark {
    match stopped {
        "yes" | "caught; the test stopped it" => Mark::Pass,
        "not tried" | "not shown" | "not measured" => Mark::NotRun,
        _ => Mark::Fail,
    }
}

/// The answer's graphs, each with its numbers folded under it; then the faults.
fn answer_graphs(ui: &mut egui::Ui, answer: &Answer) {
    for graph in &answer.graphs {
        ui.add_space(10.0);
        ui.label(egui::RichText::new(&graph.title).strong().size(19.0));
        answer_graph(ui, graph);
    }
    if let Some(faults) = &answer.faults {
        ui.add_space(10.0);
        ui.label(
            egui::RichText::new("Faults on purpose: did each stop the car?")
                .strong()
                .size(19.0),
        );
        faults_list(ui, faults);
    }
}

/// One line a fault: its mark, the fault, how long against the time allowed.
fn faults_list(ui: &mut egui::Ui, faults: &Faults) {
    if !faults.missing.is_empty() {
        ui.label(egui::RichText::new(&faults.missing).strong().color(AMBER));
        return;
    }
    for fault in &faults.rows {
        let time = match (fault.seconds.as_str(), fault.limit.as_str()) {
            ("", _) => fault.stopped.clone(),
            (seconds, "") => format!("{}: {seconds}", fault.stopped),
            (seconds, limit) => format!("{}: {seconds} (allowed {limit})", fault.stopped),
        };
        ui.horizontal_top(|ui| {
            mark(ui, fault_mark(&fault.stopped), 22.0);
            ui.add(
                egui::Label::new(egui::RichText::new(format!("{}  ·  {time}", fault.fault))).wrap(),
            )
            .on_hover_text(&fault.from);
        });
    }
}

/// A step: its mark, its line, its graph, a few of its numbers, its own Run.
fn step_view(
    ui: &mut egui::Ui,
    session: &Session,
    rung: &Rung,
    test: &SingleTest,
    actions: &mut Vec<Action>,
) {
    let index = rung
        .tests
        .iter()
        .position(|t| t.name == test.name)
        .map_or(0, |i| i + 1);
    ui.heading(format!(
        "Step {index} of {} · {}",
        rung.tests.len(),
        screen::short(&test.title)
    ));
    ui.label(
        egui::RichText::new(format!(
            "Rung {}. {} (on the testing plan: {})",
            rung.number, test.title, test.number
        ))
        .color(GREY),
    );
    let report = session.report();
    let step = report.and_then(|r| r.step(&test.name));
    let now = session
        .now_running()
        .is_some_and(|n| n.rung == rung.id && n.step == Some(test.name.as_str()));
    let which = if now {
        Mark::Running
    } else {
        step.map_or(Mark::NotRun, |s| s.status.into())
    };
    ui.horizontal(|ui| {
        mark(ui, which, 34.0);
        let word = match (now, step) {
            (true, _) => "RUNNING NOW",
            (false, Some(step)) => step.status.word(),
            (false, None) => "NOT RUN YET",
        };
        ui.label(
            egui::RichText::new(word)
                .strong()
                .size(24.0)
                .color(colour(which)),
        );
    });
    if now {
        let words = if step.is_some() {
            "Watch the car in the simulator's picture. Below: this step in the run before."
        } else {
            "Watch the car in the simulator's picture. Its result comes when the rung ends."
        };
        ui.label(egui::RichText::new(words).color(GREY));
    }
    let answer = report.and_then(|r| r.answer.as_ref()).filter(|a| a.found);
    if let Some(step) = step {
        ui.horizontal_top(|ui| {
            mark(ui, step.status.into(), 22.0);
            let words = egui::RichText::new(screen::first_part(&step.detail)).size(18.0);
            ui.add(egui::Label::new(words).wrap())
                .on_hover_text(&step.detail);
        });
        let fault = answer
            .and_then(|a| a.faults.as_ref())
            .and_then(|f| f.rows.iter().find(|r| r.name == test.name));
        if let Some(fault) = fault {
            let time = if fault.limit.is_empty() {
                fault.seconds.clone()
            } else {
                format!("{} (allowed {})", fault.seconds, fault.limit)
            };
            marked(
                ui,
                fault_mark(&fault.stopped),
                &format!("Was the car stopped? {}  ·  {time}", fault.stopped),
            );
        }
        for number in step.numbers.iter().take(STEP_NUMBERS) {
            let note = if number.note.is_empty() {
                String::new()
            } else {
                format!("  ({})", number.note)
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(format!("{}:", number.what));
                ui.strong(number.measured());
                ui.label(egui::RichText::new(note).color(GREY));
            });
        }
    } else if !now {
        ui.label(egui::RichText::new("No run of this step yet.").color(GREY));
    }
    ui.horizontal_wrapped(|ui| {
        let button = session.test_button(&test.name);
        let ready = matches!(button, Some(RunButton::Ready(_)));
        let run = egui::Button::new(egui::RichText::new("▶  Run this step alone").size(18.0));
        if ui
            .add_enabled(ready, run)
            .on_hover_text(format!(
                "In the simulator only, and not counted: a rung passes whole. {}",
                test.command
            ))
            .clicked()
        {
            actions.push(Action::RunTest(test.name.clone()));
        }
        if let Some(RunButton::Off(why)) = &button {
            ui.label(egui::RichText::new(format!("Off: {why}")).color(GREY));
        }
    });
    // Its graph: its own, else the answer's graph that judges it.
    let judged_by = answer.and_then(|a| {
        a.graphs
            .iter()
            .find(|g| g.judged.contains(&format!("({})", test.name)))
    });
    match (step.and_then(|s| s.graph.as_ref()), judged_by) {
        (Some(graph), _) => self::graph(
            ui,
            graph.lines(),
            Graph::TIME_LABEL,
            &graph.value_label(),
            &graph.unit,
            [Graph::COMMANDED, Graph::MEASURED],
            true,
        ),
        (None, Some(graph)) => {
            ui.label(egui::RichText::new(&graph.title).strong().size(19.0));
            answer_graph(ui, graph);
        }
        (None, None) => {}
    }
    if let Some(step) = step {
        if step.numbers.len() > STEP_NUMBERS || !step.yaml.is_empty() {
            egui::CollapsingHeader::new(format!("All its numbers ({})", step.numbers.len()))
                .id_salt(("numbers", &step.name))
                .show(ui, |ui| step_numbers(ui, step));
        }
    }
}

/// The rest of a rung, folded: its words, which run is shown, every step's table, fits.
fn more(
    ui: &mut egui::Ui,
    session: &Session,
    rung: &Rung,
    report: Option<&Report>,
    actions: &mut Vec<Action>,
) {
    named(ui, "It passes when", &rung.passes);
    named(ui, "It goes in the final report's chapter", &rung.chapter);
    named(ui, "More about it", &rung.how);
    if let Some(runs_in) = session.runs_in() {
        ui.add(egui::Label::new(runs_in.to_string()).wrap());
    }
    if !rung.after.is_empty() {
        named(ui, "After its run", &rung.after);
    }
    side(ui, &rung.sim);
    ui.horizontal_wrapped(|ui| {
        ui.strong("Show");
        for which in Which::ALL {
            if ui
                .selectable_label(session.which() == which, which.words())
                .on_hover_text(
                    "A whole run of the rung counts on the ladder. One part run alone, or a \
                     run typed in a terminal, does not.",
                )
                .clicked()
            {
                actions.push(Action::Show(which));
            }
        }
    });
    let Some(report) = report else {
        return;
    };
    if let Some(answer) = report.answer.as_ref().filter(|a| a.found) {
        ui.add(egui::Label::new(egui::RichText::new(&answer.verdict.words)).wrap());
        ui.label(
            egui::RichText::new(format!(
                "Run {} in {}. The code's version (commit): {}. {}",
                answer.started,
                answer.place,
                answer.commit,
                answer.report_words()
            ))
            .color(GREY),
        );
    }
    if !report.found {
        return;
    }
    ui.label(egui::RichText::new(format!("{} {}", report.standing(), report.folder)).color(GREY));
    ui.strong(format!("Every step of the run ({})", report.counts));
    steps_table(ui, report, session.step(), actions);
    if !report.fits.is_empty() {
        fits_table(ui, &report.fits);
    }
}

/// A name and its words on one wrapped line.
fn named(ui: &mut egui::Ui, name: &str, words: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.strong(format!("{name}:"));
        ui.label(words);
    });
}

/// One graph of the answer, its numbers folded under it; or why it was not measured.
fn answer_graph(ui: &mut egui::Ui, graph: &AnswerGraph) {
    let Some(lines) = graph.lines() else {
        ui.label(egui::RichText::new(&graph.missing).strong().color(AMBER));
        return;
    };
    self::graph(
        ui,
        lines,
        &graph.x_label,
        &graph.y_label,
        &graph.unit,
        [&graph.asked_words, &graph.measured_words],
        false,
    );
    egui::CollapsingHeader::new("Its numbers")
        .id_salt(("answer-numbers", &graph.id))
        .show(ui, |ui| {
            ui.label(&graph.asks);
            words_table(
                ui,
                &graph.id,
                &graph.columns,
                graph.rows.iter().map(Vec::as_slice),
            );
            for fact in &graph.facts {
                if let [what, value] = fact.as_slice() {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!("{what}:"));
                        ui.strong(value);
                    });
                }
            }
            for note in graph.notes.iter().filter(|n| !n.is_empty()) {
                ui.add(egui::Label::new(egui::RichText::new(note).color(GREY)).wrap());
            }
            let from = format!("From {}. On the car: {}.", graph.from, graph.car);
            ui.add(egui::Label::new(egui::RichText::new(from).color(GREY)).wrap());
        });
}

/// A table of words: the tool's own cells, as it wrote them.
fn words_table<'a>(
    ui: &mut egui::Ui,
    id: &str,
    columns: &[String],
    rows: impl Iterator<Item = &'a [String]>,
) {
    egui::Grid::new(("words", id))
        .num_columns(columns.len())
        .striped(true)
        .spacing(egui::vec2(16.0, 4.0))
        .show(ui, |ui| {
            for column in columns {
                ui.strong(column);
            }
            ui.end_row();
            for row in rows {
                for (i, cell) in row.iter().enumerate() {
                    if i == 0 {
                        ui.label(cell);
                    } else {
                        ui.strong(cell);
                    }
                }
                ui.end_row();
            }
        });
}

/// A step's result on its colour, in its word.
fn status_pill(ui: &mut egui::Ui, status: Status) {
    let (fill, text) = match status {
        Status::Pass => (GREEN, DARK),
        Status::Fail => (RED, DARK),
        Status::Skipped => (GREY, DARK),
        Status::NotRun => (SHUT, BRIGHT),
    };
    egui::Frame::new()
        .fill(fill)
        .corner_radius(3.0)
        .inner_margin(egui::vec2(8.0, 0.0))
        .show(ui, |ui| {
            ui.label(egui::RichText::new(status.word()).strong().color(text));
        });
}

fn steps_table(
    ui: &mut egui::Ui,
    report: &Report,
    chosen: Option<&StepRow>,
    actions: &mut Vec<Action>,
) {
    egui::Grid::new("steps")
        .num_columns(3)
        .striped(true)
        .spacing(egui::vec2(12.0, 2.0))
        .show(ui, |ui| {
            for heading in ["Step", "Result", "What happened; its vehicle.yaml lines"] {
                ui.strong(heading);
            }
            ui.end_row();
            for step in &report.steps {
                let is_chosen = chosen.is_some_and(|c| c.name == step.name);
                let name = format!("{} {}", step.number, step.name);
                if ui
                    .selectable_label(is_chosen, name)
                    .on_hover_text("Show this step on the right")
                    .clicked()
                {
                    actions.push(Action::PickStep(step.name.clone()));
                }
                // In a row of its own height: a cell would stretch the pill.
                ui.horizontal(|ui| status_pill(ui, step.status));
                let short: String = step.detail.chars().take(DETAIL_CHARS).collect();
                let cut = short.len() < step.detail.len();
                let shown = if cut { format!("{short}...") } else { short };
                ui.vertical(|ui| {
                    ui.label(shown).on_hover_text(&step.detail);
                    if !step.yaml.is_empty() {
                        let lines = egui::RichText::new(step.yaml.join("; "));
                        ui.label(lines.monospace().size(13.0));
                    }
                });
                ui.end_row();
            }
        });
}

/// Every number of a step, and its `vehicle.yaml` lines.
fn step_numbers(ui: &mut egui::Ui, step: &StepRow) {
    if !step.yaml.is_empty() {
        ui.label(egui::RichText::new(step.yaml.join("; ")).monospace());
    }
    egui::Grid::new(("numbers", &step.name))
        .num_columns(4)
        .striped(true)
        .spacing(egui::vec2(14.0, 4.0))
        .show(ui, |ui| {
            for heading in ["What", "Measured", "vehicle.yaml now", "Note"] {
                ui.strong(heading);
            }
            ui.end_row();
            for number in &step.numbers {
                ui.label(&number.what);
                ui.strong(number.measured());
                ui.label(&number.now);
                ui.label(egui::RichText::new(&number.note).color(GREY));
                ui.end_row();
            }
        });
}

/// A hallway session's fitted numbers, each with its error bar and whether to trust it.
fn fits_table(ui: &mut egui::Ui, fits: &[Fit]) {
    ui.add_space(6.0);
    ui.strong("The session's fits (mean ± the passes' spread)");
    egui::Grid::new("fits")
        .num_columns(4)
        .striped(true)
        .spacing(egui::vec2(14.0, 4.0))
        .show(ui, |ui| {
            for heading in ["Number", "Measured", "vehicle.yaml now", "Trust"] {
                ui.strong(heading);
            }
            ui.end_row();
            for fit in fits {
                ui.label(&fit.name);
                ui.strong(fit.measured());
                ui.label(fit.now.map_or_else(String::new, |now| format!("{now}")));
                let colour = if fit.trusted { BRIGHT } else { AMBER };
                ui.label(egui::RichText::new(fit.trust()).color(colour));
                ui.end_row();
            }
        });
}

/// One graph: what was asked for (dashed) against what was measured (solid), over the
/// run's time (or the graph's own x: `x_label`). One value axis; the axes and the legend
/// say what they are in words; hover reads both lines.
fn graph(
    ui: &mut egui::Ui,
    graph: Lines<'_>,
    x_label: &str,
    value_label: &str,
    unit: &str,
    legend: [&str; 2],
    with_gap: bool,
) {
    let (Some(time), Some(values)) = (graph.time(), graph.values()) else {
        ui.label(egui::RichText::new("No graph: the log has no points.").color(GREY));
        return;
    };
    // The legend: a sample of each line, then its name in the text's own colour.
    ui.horizontal(|ui| {
        for (words, colour, dashed) in [(legend[0], COMMANDED, true), (legend[1], MEASURED, false)]
        {
            let (sample, _) = ui.allocate_exact_size(egui::vec2(44.0, 14.0), egui::Sense::hover());
            let ends = [sample.left_center(), sample.right_center()];
            let stroke = egui::Stroke::new(2.5, colour);
            if dashed {
                ui.painter()
                    .extend(egui::Shape::dashed_line(&ends, stroke, 8.0, 5.0));
            } else {
                ui.painter().line_segment(ends, stroke);
            }
            ui.label(words);
            ui.add_space(14.0);
        }
        // The widest gap, for a step's own graph; an answer's graph has its table instead.
        if let Some((when, gap)) = graph.widest_gap().filter(|_| with_gap) {
            ui.label(
                egui::RichText::new(format!("widest gap {gap:.2} {unit} at {when:.1} s"))
                    .color(GREY),
            );
        }
    });
    let size = egui::vec2(ui.available_width().clamp(360.0, 820.0), 230.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let plot = egui::Rect::from_min_max(
        rect.min + egui::vec2(58.0, 26.0),
        rect.max - egui::vec2(18.0, 44.0),
    );
    let painter = ui.painter_at(rect);
    let font = egui::FontId::proportional(14.0);
    #[allow(clippy::cast_possible_truncation)]
    let place = |t: f64, v: f64| {
        egui::pos2(
            plot.left() + plot.width() * time.share(t) as f32,
            plot.bottom() - plot.height() * values.share(v) as f32,
        )
    };
    // Recessive grid, round numbers on both axes.
    for v in values.ticks(4) {
        let y = place(time.low, v).y;
        painter.line_segment(
            [egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)],
            egui::Stroke::new(1.0, GRID),
        );
        painter.text(
            egui::pos2(plot.left() - 8.0, y),
            egui::Align2::RIGHT_CENTER,
            tick_label(v),
            font.clone(),
            GREY,
        );
    }
    for t in time.ticks(6) {
        let x = place(t, values.low).x;
        painter.line_segment(
            [
                egui::pos2(x, plot.bottom()),
                egui::pos2(x, plot.bottom() + 5.0),
            ],
            egui::Stroke::new(1.0, GREY),
        );
        painter.text(
            egui::pos2(x, plot.bottom() + 8.0),
            egui::Align2::CENTER_TOP,
            tick_label(t),
            font.clone(),
            GREY,
        );
    }
    painter.line_segment(
        [plot.left_bottom(), plot.right_bottom()],
        egui::Stroke::new(1.0, GREY),
    );
    painter.text(
        egui::pos2(rect.left(), rect.top() + 2.0),
        egui::Align2::LEFT_TOP,
        value_label,
        font.clone(),
        BRIGHT,
    );
    painter.text(
        egui::pos2(plot.center().x, rect.bottom() - 2.0),
        egui::Align2::CENTER_BOTTOM,
        x_label,
        font,
        BRIGHT,
    );
    let line =
        |values| -> Vec<egui::Pos2> { graph.points(values).map(|(t, v)| place(t, v)).collect() };
    let asked: Vec<egui::Pos2> = graph.asked_points().map(|(t, v)| place(t, v)).collect();
    painter.extend(egui::Shape::dashed_line(
        &asked,
        egui::Stroke::new(2.0, COMMANDED),
        8.0,
        5.0,
    ));
    painter.add(egui::Shape::line(
        line(graph.measured),
        egui::Stroke::new(2.0, MEASURED),
    ));
    // Hover: a crosshair at the nearest sample, and both lines' values in words.
    let Some(pointer) = response.hover_pos().filter(|p| plot.contains(*p)) else {
        return;
    };
    let nearest = graph
        .t
        .iter()
        .enumerate()
        .map(|(i, &t)| (i, (place(t, values.low).x - pointer.x).abs()))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i);
    let read = nearest.and_then(|i| graph.at(i));
    if let Some((t, asked, got)) = read {
        let x = place(t, values.low).x;
        painter.line_segment(
            [egui::pos2(x, plot.top()), egui::pos2(x, plot.bottom())],
            egui::Stroke::new(1.0, GREY),
        );
        response.on_hover_text_at_pointer(format!(
            "{x_label}: {t:.2}\nasked for {asked:.3} {unit}\nmeasured {got:.3} {unit}"
        ));
    }
}

/// One cell: the state in words, on its colour; a shut one says so and why.
fn cell(ui: &mut egui::Ui, cell: &Cell<'_>) {
    let (fill, text) = match cell.state {
        State::Pass => (GREEN, DARK),
        State::Fail => (RED, DARK),
        State::NotRun if cell.shut => (SHUT, BRIGHT),
        State::NotRun => (GREY, DARK),
        State::NotBuilt => (DARK, GREY),
    };
    let response = pill(ui, &cell.words(), fill, text);
    if cell.shut {
        response.on_hover_text(format!("Shut:\n{}", cell.why_shut.join("\n")));
    }
}

/// One side's newest result, and what keeps it shut.
fn side(ui: &mut egui::Ui, side: &Side) {
    cell(ui, &Cell::of(side));
    if side.state != State::NotRun {
        for (name, words) in [
            ("Last result", &side.when),
            ("The code's version (commit)", &side.commit),
            ("Its files are in", &side.report),
            ("Passed although shut, because", &side.override_reason),
        ] {
            if !words.is_empty() {
                named(ui, name, words);
            }
        }
    }
    for why in &side.blocked_by {
        ui.label(egui::RichText::new(format!("Shut: {why}")).color(AMBER));
    }
}

// ---- the tabs off the main screen ------------------------------------------------------

/// The checks that move no car, each in words with its own Run. They never open or shut a
/// rung.
fn before_you_start(
    ui: &mut egui::Ui,
    session: &Session,
    ladder: &Ladder,
    actions: &mut Vec<Action>,
) {
    ui.heading("Before you start");
    ui.label(egui::RichText::new("These move no car, and block no rung.").color(GREY));
    for check in &ladder.checks {
        let which = match check.side.state {
            State::Pass => Mark::Pass,
            State::Fail => Mark::Fail,
            State::NotRun | State::NotBuilt => Mark::NotRun,
        };
        ui.horizontal(|ui| {
            mark(ui, which, 24.0);
            let button = session.check_button(&check.id);
            let ready = matches!(button, Some(RunButton::Ready(_)));
            let hover = match &button {
                Some(RunButton::Off(why)) => format!("Off: {why}"),
                _ => format!("It runs: {}", check.side.command),
            };
            if ui
                .add_enabled(ready, egui::Button::new("▶ Run").small())
                .on_hover_text(&hover)
                .on_disabled_hover_text(&hover)
                .clicked()
            {
                actions.push(Action::RunCheck(check.id.clone()));
            }
            ui.label(check_words(check));
        });
    }
    if !ladder.note.is_empty() {
        ui.label(egui::RichText::new(&ladder.note).small().color(GREY));
    }
}

/// "The simulated car: on stands / on the ground", and the one button that changes it.
/// Off, with the reason, unless a simulator runs on this computer.
fn jacks(ui: &mut egui::Ui, session: &Session, actions: &mut Vec<Action>) {
    ui.heading("The simulated car");
    ui.horizontal_wrapped(|ui| {
        let state = session.jacks();
        let colour = match state {
            Jacks::OnStands => AMBER,
            Jacks::OnGround => GREEN,
            _ => GREY,
        };
        ui.label(
            egui::RichText::new(state.to_string())
                .strong()
                .color(colour),
        );
        let button = egui::Button::new(state.button_words());
        if ui
            .add_enabled(session.jacks_button().is_some(), button)
            .on_hover_text("Ravensim only, on this computer: pixi run jacks up|down --sim")
            .clicked()
        {
            actions.push(Action::Jacks);
        }
        if let Some(notice) = session.jacks_said() {
            said(ui, notice, "Done", "REFUSED");
        }
    });
}

/// The car's side: its result, and its command to copy; nothing here runs it.
fn car(ui: &mut egui::Ui, rung: &Rung) {
    ui.heading(format!("Rung {} on the car", rung.number));
    side(ui, &rung.car);
    match CarSide::of(rung) {
        CarSide::Command(command) => {
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(command).monospace());
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(command.to_owned());
                }
            });
        }
        CarSide::ByHand { how } => {
            ui.label(format!("No one command: it is done by hand ({how})."));
        }
    }
    ui.label(egui::RichText::new(CAR_RULE).strong());
}

/// The research watch, set apart from the ladder: its own tab.
fn research(ui: &mut egui::Ui, session: &Session, actions: &mut Vec<Action>) {
    ui.label(
        egui::RichText::new(ladder_core::research::HEADING)
            .strong()
            .color(AMBER),
    );
    ui.add(egui::Label::new(egui::RichText::new(ladder_core::research::RULE).color(GREY)).wrap());
    egui::Grid::new("research")
        .num_columns(3)
        .spacing(egui::vec2(14.0, 6.0))
        .show(ui, |ui| {
            for watch in Watch::ALL {
                let button = session.watch_button(watch);
                let ready = matches!(button, WatchButton::Ready(_));
                let hover = match &button {
                    WatchButton::Ready(command) => command.line(),
                    WatchButton::Off(why) => format!("Off: {why}"),
                };
                if ui
                    .add_enabled(ready, egui::Button::new("Run"))
                    .on_hover_text(&hover)
                    .on_disabled_hover_text(&hover)
                    .clicked()
                {
                    actions.push(Action::Watch(watch));
                }
                ui.strong(format!("barrier-watch {}", watch.word()));
                ui.label(watch.says());
                ui.end_row();
            }
        });
}

fn record_form(ui: &mut egui::Ui, session: &mut Session, rung: &Rung, actions: &mut Vec<Action>) {
    ui.label(format!(
        "For a test a person ran themselves: the result is kept for rung {}.",
        rung.number
    ));
    let form = &mut session.form;
    ui.horizontal(|ui| {
        ui.strong("Result");
        ui.radio_value(&mut form.outcome, Outcome::Pass, "pass");
        ui.radio_value(&mut form.outcome, Outcome::Fail, "fail");
        ui.add_space(24.0);
        ui.strong("Where");
        for place in Place::ALL {
            ui.radio_value(&mut form.place, place, place.heading());
        }
    });
    egui::Grid::new("form").num_columns(2).show(ui, |ui| {
        ui.strong("Note");
        ui.add(
            egui::TextEdit::singleline(&mut form.note)
                .hint_text("what was seen: 2.5 m/s, dry")
                .desired_width(520.0),
        );
        ui.end_row();
        ui.strong("Override");
        ui.add(
            egui::TextEdit::singleline(&mut form.override_reason)
                .hint_text("why a shut rung is passed anyway")
                .desired_width(520.0),
        );
        ui.end_row();
    });
    if form.override_expected(rung) && form.override_reason.trim().is_empty() {
        ui.label(
            egui::RichText::new("This side is shut: the tool wants an override reason for a pass.")
                .color(AMBER),
        );
    }
    let busy = session.is_recording();
    ui.horizontal_wrapped(|ui| {
        if ui.add_enabled(!busy, egui::Button::new("Record")).clicked() {
            actions.push(Action::Record);
        }
        if busy {
            ui.label("recording...");
        }
        if let Some(notice) = session.recorded() {
            said(ui, notice, "Recorded", "REFUSED");
        }
    });
}

/// A notice with its kind in words, not only in colour.
fn said(ui: &mut egui::Ui, notice: &Notice, good: &str, bad: &str) {
    let (word, colour) = if notice.good {
        (good, GREEN)
    } else {
        (bad, RED)
    };
    let text = if notice.text.starts_with(word) {
        notice.text.clone()
    } else {
        format!("{word}: {}", notice.text)
    };
    ui.label(egui::RichText::new(text).strong().color(colour));
}

// ---- the bottom: messages --------------------------------------------------------------

/// The messages: one line each, newest at the bottom. This window's run, or else the
/// `ladder all --sim` session's newest lines (one typed in a terminal too).
fn messages(ui: &mut egui::Ui, session: &Session) {
    heading_small(ui, "MESSAGES");
    let console: Vec<&str> = session.console().collect();
    let lines: Vec<&str> = if console.is_empty() {
        session
            .live()
            .map(|live| live.lines.iter().map(String::as_str).collect())
            .unwrap_or_default()
    } else {
        console
    };
    egui::ScrollArea::vertical()
        .id_salt("messages")
        .auto_shrink([false, false])
        .stick_to_bottom(true)
        .show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            if lines.is_empty() {
                ui.label(egui::RichText::new("No messages yet.").color(GREY));
            }
            for line in lines {
                ui.label(egui::RichText::new(line).monospace());
            }
        });
}
