//! One node with an echo radio: it hears what it sends. Many nodes in one
//! process need the simulator device (`radio-device-simulator`).

use std::io::Write;

use embassy_executor::Spawner;
use embassy_time::Timer;
use moonblokz_radio_lib::node_scope::{current_node, in_node};
use moonblokz_radio_lib::radio_devices::RadioDevice;
use moonblokz_radio_lib::{
    IncomingMessageItem, RadioCommunicationManager, RadioConfiguration, RadioMessage, ScoringMatrix,
};

const NODE: u32 = 1;

#[embassy_executor::task]
async fn send(radio: &'static RadioCommunicationManager) {
    in_node(NODE, async {
        for sequence in 0.. {
            log::info!("sending block {sequence}");
            let payload = [sequence as u8; 1111];
            let message = RadioMessage::add_block_with(NODE, sequence, &payload);
            if radio.send_message(message).is_err() {
                log::error!("the message was not taken");
            }
            Timer::after_secs(5).await;
        }
    })
    .await
}

#[embassy_executor::task]
async fn receive(radio: &'static RadioCommunicationManager) {
    in_node(NODE, async {
        loop {
            match radio.receive_message().await {
                Ok(IncomingMessageItem::NewMessage(message)) => log::info!(
                    "received message: from node {}, type {}, length {}",
                    message.sender_node_id(),
                    message.message_type(),
                    message.length()
                ),
                Ok(IncomingMessageItem::CheckIfAlreadyHaveMessage(..)) => {}
                Err(_) => log::error!("receiving failed"),
            }
        }
    })
    .await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    env_logger::Builder::new()
        .filter_level(log::LevelFilter::Debug)
        // The library's lines do not contain the node: the logger writes it.
        .format(|out, record| {
            let node = current_node().map_or(String::new(), |node| format!("[{node}] "));
            let (level, target) = (record.level(), record.target());
            writeln!(out, "[{level} {target}] {node}{}", record.args())
        })
        .init();

    let radio = Box::leak(Box::new(RadioCommunicationManager::new()));
    let configuration = RadioConfiguration {
        delay_between_tx_packets: 1,
        delay_between_tx_messages: 10,
        echo_request_minimal_interval: 1440,
        echo_messages_target_interval: 100,
        echo_gathering_timeout: 10,
        relay_position_delay: 1,
        scoring_matrix: ScoringMatrix::new([[1, 1, 1, 1]; 4], 16, 48, 0),
        retry_interval_for_missing_packets: 60,
        tx_maximum_random_delay: 200,
    };
    radio
        .initialize(
            configuration,
            &spawner,
            RadioDevice::new(),
            NODE,
            NODE.into(),
        )
        .expect("the radio starts");
    spawner.spawn(send(radio)).expect("a free task");
    spawner.spawn(receive(radio)).expect("a free task");
}
