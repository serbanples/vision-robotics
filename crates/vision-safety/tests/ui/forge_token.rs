// An `ArmToken` can't be written outside `vision-safety`.
use vision_safety::ArmToken;

fn main() {
    let _token = ArmToken { _private: () };
}
