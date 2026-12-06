//! Zero-dependency multi-core parallel execution helpers built purely on `std::thread::scope`.

use std::thread;

/// Maps `f` over `items` in parallel across available CPU cores using scoped OS threads
/// (zero external crates, `#![forbid(unsafe_code)]`), preserving exact deterministic output order.
/// Falls back to sequential execution for small workloads (`items.len() < min_parallel_len`).
pub fn parallel_map<T, R, F>(items: &[T], min_parallel_len: usize, f: F) -> Vec<R>
where
    T: Sync,
    R: Send,
    F: Fn(&T) -> R + Sync,
{
    let n = items.len();
    if n == 0 {
        return Vec::new();
    }
    let workers = thread::available_parallelism()
        .map(|p| p.get())
        .unwrap_or(1)
        .min(n);

    if workers <= 1 || n < min_parallel_len.max(2) {
        return items.iter().map(f).collect();
    }

    let chunk_size = n.div_ceil(workers);
    let f_ref = &f;
    let chunks_out: Vec<Vec<R>> = thread::scope(|s| {
        let mut handles = Vec::with_capacity(workers);
        for chunk in items.chunks(chunk_size) {
            handles.push(s.spawn(move || chunk.iter().map(f_ref).collect::<Vec<R>>()));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("parallel_map worker panicked"))
            .collect()
    });

    let mut result = Vec::with_capacity(n);
    for c in chunks_out {
        result.extend(c);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_map_preserves_exact_order_and_matches_sequential() {
        let input: Vec<u64> = (0..512).collect();
        let out = parallel_map(&input, 16, |&x| x * x + 3 * x + 1);
        assert_eq!(out.len(), input.len());
        for (i, &v) in out.iter().enumerate() {
            let x = i as u64;
            assert_eq!(v, x * x + 3 * x + 1);
        }
    }
}
