fn main() {
    if let Err(err) = akars::robot::prelim::entry() {
        // The maintenance client captures only the fixed program's stdout.
        println!("R09_ERROR {err}");
        std::process::exit(1);
    }
}
