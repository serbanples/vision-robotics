//! A generated client and server talk over a real socket (step 2): `Control.Stop` answers, the session metadata
//! arrives, and the RPCs nobody implemented say so.

use tokio_stream::wrappers::TcpListenerStream;
use tonic::{Request, Response, Status, Streaming};
use vision_proto::v1::control_client::ControlClient;
use vision_proto::v1::control_server::{Control, ControlServer};
use vision_proto::v1::{
    ArmRef, Empty, JogInput, JogResult, MotionResult, MoveJRequest, MoveLRequest, PoseList, SavePoseRequest,
    SpeedScale, StopReply, StopRequest, stop_request,
};
use vision_proto::{SESSION_HEADER, v1};

/// Answers `Stop` with the arm it was asked to stop, prefixed by the session it came from.
struct StopOnly;

#[tonic::async_trait]
impl Control for StopOnly {
    async fn jog(&self, _: Request<Streaming<JogInput>>) -> Result<Response<JogResult>, Status> {
        Err(Status::unimplemented("jog"))
    }
    async fn move_j(&self, _: Request<MoveJRequest>) -> Result<Response<MotionResult>, Status> {
        Err(Status::unimplemented("move_j"))
    }
    async fn move_l(&self, _: Request<MoveLRequest>) -> Result<Response<MotionResult>, Status> {
        Err(Status::unimplemented("move_l"))
    }
    async fn home(&self, _: Request<ArmRef>) -> Result<Response<MotionResult>, Status> {
        Err(Status::unimplemented("home"))
    }
    async fn stop(&self, request: Request<StopRequest>) -> Result<Response<StopReply>, Status> {
        let session = request
            .metadata()
            .get(SESSION_HEADER)
            .and_then(|v| v.to_str().ok())
            .ok_or_else(|| Status::unauthenticated("no session"))?
            .to_owned();
        let arms = match request.into_inner().target {
            Some(stop_request::Target::Arm(arm)) => vec![format!("{session}:{arm}")],
            Some(stop_request::Target::All(_)) => vec![format!("{session}:all")],
            None => return Err(Status::invalid_argument("StopRequest.target is missing")),
        };
        Ok(Response::new(StopReply { arms }))
    }
    async fn set_speed_scale(&self, _: Request<SpeedScale>) -> Result<Response<Empty>, Status> {
        Err(Status::unimplemented("set_speed_scale"))
    }
    async fn save_pose(&self, _: Request<SavePoseRequest>) -> Result<Response<Empty>, Status> {
        Err(Status::unimplemented("save_pose"))
    }
    async fn list_poses(&self, _: Request<ArmRef>) -> Result<Response<PoseList>, Status> {
        Err(Status::unimplemented("list_poses"))
    }
    async fn reset_sim(&self, _: Request<Empty>) -> Result<Response<Empty>, Status> {
        Err(Status::unimplemented("reset_sim"))
    }
}

fn with_session<T>(message: T) -> Request<T> {
    let mut request = Request::new(message);
    request.metadata_mut().insert(SESSION_HEADER, "s-1".parse().unwrap());
    request
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_generated_client_stops_through_a_generated_server() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(ControlServer::new(StopOnly))
            .serve_with_incoming(TcpListenerStream::new(listener)),
    );

    let channel = tonic::transport::Endpoint::from_shared(format!("http://{addr}")).unwrap().connect().await.unwrap();
    let mut client = ControlClient::new(channel);

    let one = StopRequest { target: Some(stop_request::Target::Arm("ur5e-3".to_owned())) };
    assert_eq!(client.stop(with_session(one)).await.unwrap().into_inner().arms, ["s-1:ur5e-3"]);

    let all = StopRequest { target: Some(stop_request::Target::All(v1::Empty {})) };
    assert_eq!(client.stop(with_session(all)).await.unwrap().into_inner().arms, ["s-1:all"]);

    let no_session = client.stop(Request::new(StopRequest::default())).await.unwrap_err();
    assert_eq!(no_session.code(), tonic::Code::Unauthenticated);

    let unimplemented = client.reset_sim(with_session(Empty {})).await.unwrap_err();
    assert_eq!(unimplemented.code(), tonic::Code::Unimplemented);

    server.abort();
}
