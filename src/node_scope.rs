//! Whose task is running (DEC-626).
//!
//! No log record contains the node's own identifier: the receiving logger puts
//! it in front of the line. On a device that is the console's log prefix. On
//! a host many nodes share one executor thread, so each node's futures run in
//! [`in_node`], and the logger asks [`current_node`].

use core::future::Future;

/// Runs `future` as node `node`: every poll of it, and nothing else, sees the
/// node in [`current_node`].
#[cfg(feature = "std")]
pub async fn in_node<F: Future>(node: u32, future: F) -> F::Output {
    let mut future = core::pin::pin!(future);
    core::future::poll_fn(|cx| {
        let _entered = Entered(CURRENT.replace(Some(node)));
        future.as_mut().poll(cx)
    })
    .await
}

/// A device has one node, whose logger knows it: the future itself.
#[cfg(not(feature = "std"))]
pub(crate) fn in_node<F: Future>(_node: u32, future: F) -> F {
    future
}

/// The node whose future this thread is polling, `None` outside [`in_node`].
#[cfg(feature = "std")]
pub fn current_node() -> Option<u32> {
    CURRENT.get()
}

#[cfg(feature = "std")]
std::thread_local! {
    static CURRENT: core::cell::Cell<Option<u32>> = const { core::cell::Cell::new(None) };
}

/// Puts the outer node back when the poll ends, by a panic too.
#[cfg(feature = "std")]
struct Entered(Option<u32>);

#[cfg(feature = "std")]
impl Drop for Entered {
    fn drop(&mut self) {
        CURRENT.set(self.0);
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use embassy_futures::block_on;
    use embassy_futures::join::join;
    use embassy_futures::yield_now;

    async fn seen(turns: usize) -> std::vec::Vec<Option<u32>> {
        let mut seen = std::vec::Vec::new();
        for _ in 0..turns {
            seen.push(current_node());
            yield_now().await;
        }
        seen
    }

    #[test]
    fn nodes_that_take_turns_keep_their_own_identifier() {
        assert_eq!(current_node(), None);
        let (zero, (seven, none)) = block_on(join(
            in_node(0, seen(3)),
            join(in_node(7, seen(3)), seen(3)),
        ));
        assert_eq!(zero, [Some(0); 3]);
        assert_eq!(seven, [Some(7); 3]);
        assert_eq!(none, [None; 3], "outside a node there is none");
        assert_eq!(current_node(), None);
    }

    #[test]
    fn a_nested_node_gives_the_outer_one_back() {
        let (inner, outer) = block_on(in_node(1, async {
            let inner = in_node(2, seen(2)).await;
            (inner, seen(2).await)
        }));
        assert_eq!(inner, [Some(2); 2]);
        assert_eq!(outer, [Some(1); 2]);
    }

    #[test]
    fn a_panic_in_a_node_gives_the_outer_one_back() {
        let result = std::panic::catch_unwind(|| block_on(in_node(3, async { panic!("test") })));
        assert!(result.is_err());
        assert_eq!(current_node(), None);
    }
}
