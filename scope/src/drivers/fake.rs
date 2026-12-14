//! Scripted transport for driver tests: records every command and answers
//! queries from a table.

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{Result, ScpiTransport};

#[derive(Default)]
pub(crate) struct Fake {
    log: Vec<String>,
    /// Answers per query; the last one repeats.
    replies: HashMap<String, VecDeque<Vec<u8>>>,
    last: String,
}

impl Fake {
    pub(crate) fn new() -> Self {
        Self::default().reply("SYST:ERR?", r#"0,"No error""#)
    }

    pub(crate) fn reply(self, query: &str, answer: &str) -> Self {
        self.reply_bytes(query, format!("{answer}\n").into_bytes())
    }

    pub(crate) fn reply_bytes(mut self, query: &str, answer: Vec<u8>) -> Self {
        self.replies
            .insert(query.to_string(), VecDeque::from([answer]));
        self
    }

    pub(crate) fn reply_seq<const N: usize>(mut self, query: &str, answers: [&str; N]) -> Self {
        let q = answers
            .iter()
            .map(|a| format!("{a}\n").into_bytes())
            .collect();
        self.replies.insert(query.to_string(), q);
        self
    }

    /// Every command sent so far, queries included.
    pub(crate) fn writes(&self) -> Vec<&str> {
        self.log.iter().map(String::as_str).collect()
    }
}

#[async_trait]
impl ScpiTransport for Fake {
    async fn write(&mut self, cmd: &str) -> Result<()> {
        self.log.push(cmd.to_string());
        self.last = cmd.to_string();
        Ok(())
    }

    /// Logged lossily as text, so tests can compare it like other commands.
    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        self.write(&String::from_utf8_lossy(data)).await
    }

    async fn read_bytes(&mut self) -> Result<Vec<u8>> {
        let q = self
            .replies
            .get_mut(&self.last)
            .unwrap_or_else(|| panic!("no scripted reply for '{}'", self.last));
        Ok(if q.len() > 1 {
            q.pop_front().unwrap()
        } else {
            q[0].clone()
        })
    }

    fn set_timeout(&mut self, _: Duration) {}

    fn timeout(&self) -> Duration {
        Duration::from_secs(1)
    }
}
