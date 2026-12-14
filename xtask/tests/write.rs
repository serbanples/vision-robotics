//! `write_atomic`: a reader racing a writer sees the old file or the new one, never a partial one (M1 step 2; a clean
//! gate caught `jog-replay` truncating its report while another test read it).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

#[test]
fn a_reader_never_sees_a_partial_file() {
    let dir = std::env::temp_dir().join(format!("vision-write-atomic-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("report.md");
    let a = vec![b'a'; 1 << 20];
    let b = vec![b'b'; 1 << 20];
    xtask::write_atomic(&path, &a).unwrap();

    let done = Arc::new(AtomicBool::new(false));
    let reader = {
        let (path, done) = (path.clone(), done.clone());
        std::thread::spawn(move || {
            let mut reads = 0;
            while !done.load(Ordering::SeqCst) {
                let got = std::fs::read(&path).unwrap();
                assert!(
                    got.len() == 1 << 20 && (got[0] == b'a' || got[0] == b'b'),
                    "partial read: {} bytes",
                    got.len()
                );
                assert!(got.iter().all(|c| *c == got[0]), "mixed read");
                reads += 1;
            }
            reads
        })
    };
    for i in 0..200 {
        xtask::write_atomic(&path, if i % 2 == 0 { &b } else { &a }).unwrap();
    }
    done.store(true, Ordering::SeqCst);
    let reads = reader.join().unwrap();
    assert!(reads > 0);
    let leftovers: Vec<_> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name()).collect();
    assert_eq!(leftovers, ["report.md"], "no temporary file is left behind");
    std::fs::remove_dir_all(&dir).unwrap();
}
