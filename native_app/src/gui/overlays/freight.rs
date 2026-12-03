use simulation::info_views::ReadPage;

use super::cache::{self, ViewFence, ViewTicket};

/// The map overlay uses the shared unavailable state until passage history
/// is available. Vehicle inspection reads live cargo through `manifest_at`.
pub(super) fn history_page(ticket: ViewTicket, fence: &ViewFence) -> ReadPage<()> {
    cache::stub_page(ticket, fence)
}
