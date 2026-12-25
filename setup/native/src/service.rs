use std::convert::Infallible;
use std::io::Write;
use std::net::{Ipv4Addr, SocketAddrV4};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{Context, Result, ensure};
use axum::body::Body;
use axum::extract::rejection::JsonRejection;
use axum::extract::{DefaultBodyLimit, FromRequest, Request, State};
use axum::http::{HeaderMap, HeaderValue, Method, StatusCode, header};
use axum::middleware::{self, Next};
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use directories_next::BaseDirs;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::watch;
use tokio_stream::{StreamExt, wrappers::WatchStream};

use crate::app::{
    Action, Application, ProgramMotor, calibration_error_message, follower_motors,
    programming_ports,
};

#[cfg(embedded_web_assets)]
include!(concat!(env!("OUT_DIR"), "/assets.rs"));

const COOKIE: &str = "so101_session";
const LAUNCH_PARAMETER: &str = "token";
const LOCAL_CSP: &str = "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; frame-ancestors 'none'";

#[derive(Clone, Serialize, Deserialize)]
pub struct ServiceAddress {
    pub port: u16,
    pub token: String,
}

impl ServiceAddress {
    pub fn url(&self) -> String {
        format!("http://127.0.0.1:{}", self.port)
    }

    fn launch_url(&self) -> String {
        format!("{}/?{LAUNCH_PARAMETER}={}", self.url(), self.token)
    }
}

pub struct ServiceDirectory(PathBuf);

impl ServiceDirectory {
    pub fn locate() -> Result<Self> {
        let directories =
            BaseDirs::new().context("Could not locate the current user's directories")?;
        let directory = directories
            .runtime_dir()
            .unwrap_or_else(|| directories.data_local_dir())
            .join("hebbian-so101");
        Ok(Self(directory))
    }

    fn lock_file(&self) -> Result<std::fs::File> {
        std::fs::create_dir_all(&self.0)?;
        Ok(std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(self.0.join("commissioning.lock"))?)
    }

    pub fn lock(&self) -> Result<std::fs::File> {
        let lock = self.lock_file()?;
        lock.try_lock()
            .context("Another so101 setup or maintenance command is running")?;
        Ok(lock)
    }

    fn endpoint(&self) -> PathBuf {
        self.0.join("service.json")
    }

    pub fn running_client(&self) -> Result<Option<Client>> {
        let lock = self.lock_file()?;
        match lock.try_lock() {
            Ok(()) => Ok(None),
            Err(std::fs::TryLockError::WouldBlock) => self.address()?
                .map(Client::new).map(Some)
                .context("The setup service or a maintenance command is starting. Try again in a moment."),
            Err(error) => Err(error.into()),
        }
    }

    pub fn address(&self) -> Result<Option<ServiceAddress>> {
        match std::fs::read(self.endpoint()) {
            Ok(bytes) => Ok(Some(
                serde_json::from_slice(&bytes).context("Invalid local service address")?,
            )),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(error.into()),
        }
    }

    fn launch_page(&self) -> PathBuf {
        self.0.join("setup.html")
    }

    fn publish(&self, address: &ServiceAddress) -> Result<PublishedEndpoint> {
        self.publish_private(self.endpoint(), &serde_json::to_vec(address)?)
    }

    // Browsers are opened on this page instead of the launch URL because process arguments
    // are readable by every local account.
    fn publish_launch_page(&self, address: &ServiceAddress) -> Result<PublishedEndpoint> {
        let launch_url = address.launch_url();
        let page = format!(
            "<!doctype html><meta charset=\"utf-8\"><meta name=\"referrer\" content=\"no-referrer\">\
             <meta http-equiv=\"refresh\" content=\"0;url={launch_url}\">\
             <title>SO-101 setup</title><a href=\"{launch_url}\">Open SO-101 setup</a>"
        );
        self.publish_private(self.launch_page(), page.as_bytes())
    }

    // NamedTempFile creates owner-only files, so other accounts cannot read the token.
    fn publish_private(&self, path: PathBuf, contents: &[u8]) -> Result<PublishedEndpoint> {
        let mut file = tempfile::NamedTempFile::new_in(&self.0)?;
        file.write_all(contents)?;
        file.persist(&path)?;
        Ok(PublishedEndpoint(path))
    }
}

struct PublishedEndpoint(PathBuf);

impl Drop for PublishedEndpoint {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

#[derive(Clone)]
struct HttpState {
    address: ServiceAddress,
    app: Arc<Mutex<Application>>,
    updates: watch::Receiver<Update>,
    #[cfg(not(embedded_web_assets))]
    web_root: Arc<Path>,
}

type HttpError = (StatusCode, Json<Value>);
type HttpResult<T> = Result<T, HttpError>;

/// A JSON request body whose rejection uses the API's `{ "message": … }` error
/// shape, so clients can show why a value was refused.
struct JsonRequest<T>(T);

impl<S, T> FromRequest<S> for JsonRequest<T>
where
    S: Send + Sync,
    Json<T>: FromRequest<S, Rejection = JsonRejection>,
{
    type Rejection = HttpError;

    async fn from_request(request: Request, state: &S) -> Result<Self, Self::Rejection> {
        match Json::<T>::from_request(request, state).await {
            Ok(Json(value)) => Ok(Self(value)),
            Err(rejection) => {
                let status = rejection.status();
                // The root cause is the domain error without axum's decoding preamble.
                let message = anyhow::Error::from(rejection).root_cause().to_string();
                Err((status, Json(json!({ "message": message }))))
            }
        }
    }
}

#[derive(Clone)]
struct Update {
    event: &'static str,
    payload: String,
}

#[derive(Deserialize, Serialize)]
pub struct ResetRequest {
    pub serial: String,
    pub motor_id: Option<u8>,
    pub confirmed: bool,
}

pub async fn serve(
    application: Application,
    directory: &ServiceDirectory,
    port: u16,
    no_browser: bool,
) -> Result<()> {
    #[cfg(not(embedded_web_assets))]
    let web_root = {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/web");
        let path = path
            .canonicalize()
            .ok()
            .filter(|path| path.join("index.html").is_file())
            .context("Build the setup UI first with pnpm install and pnpm build")?;
        Arc::from(path)
    };
    let address = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port);
    let listener = tokio::net::TcpListener::bind(address).await?;
    let address = ServiceAddress {
        port: listener.local_addr()?.port(),
        token: uuid::Uuid::new_v4().to_string(),
    };
    let application = Arc::new(Mutex::new(application));
    let (publish, updates) = watch::channel(Update {
        event: "view-error",
        payload: json!({"message": "Connecting to setup service"}).to_string(),
    });
    let sampling = tokio::spawn(sample(Arc::clone(&application), publish));
    let state = HttpState {
        address: address.clone(),
        app: application,
        updates,
        #[cfg(not(embedded_web_assets))]
        web_root,
    };
    let router = Router::new()
        .route("/api/action", post(action))
        .route("/api/events", get(events))
        .route("/api/state", get(view))
        .route("/api/controllers", get(controllers))
        .route("/api/motor-ids", get(motor_id_options).post(program_motor))
        .route("/api/reset", post(reset))
        .fallback(get(asset))
        .layer(DefaultBodyLimit::max(4096))
        .layer(middleware::from_fn_with_state(
            state.clone(),
            local_requests,
        ))
        .with_state(state);
    let launch_page = directory.publish_launch_page(&address)?;
    let _endpoint = directory.publish(&address)?;
    println!("SO-101 setup: {}", address.launch_url());
    if !no_browser && let Err(error) = open::that_detached(&launch_page.0) {
        eprintln!("Could not open the browser: {error}");
    }
    let outcome = tokio::select! {
        result = axum::serve(listener, router) => result,
        result = tokio::signal::ctrl_c() => result,
    };
    sampling.abort();
    outcome?;
    Ok(())
}

async fn sample(app: Arc<Mutex<Application>>, sender: watch::Sender<Update>) {
    loop {
        let app = Arc::clone(&app);
        let sender = sender.clone();
        let published = tokio::task::spawn_blocking(move || {
            let mut app = app
                .lock()
                .map_err(|_| anyhow::anyhow!("Setup service lock failed"))?;
            app.poll();
            let update = match app
                .view()
                .and_then(|view| Ok(serde_json::to_string(&view)?))
            {
                Ok(payload) => Update {
                    event: "view",
                    payload,
                },
                Err(error) => Update {
                    event: "view-error",
                    payload: json!({"message": format!("{error:#}")}).to_string(),
                },
            };
            // Publish before releasing the application lock so a pre-action sample
            // cannot arrive after an action or an authoritative state refresh.
            sender.send_replace(update);
            Ok::<_, anyhow::Error>(())
        })
        .await;
        if !matches!(published, Ok(Ok(()))) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}

async fn local_requests(State(state): State<HttpState>, request: Request, next: Next) -> Response {
    let headers = request.headers();
    let hostname = format!("127.0.0.1:{}", state.address.port);
    if headers
        .get(header::HOST)
        .and_then(|value| value.to_str().ok())
        != Some(&hostname)
    {
        return (
            StatusCode::FORBIDDEN,
            Json(json!({ "message": "Use the local setup URL." })),
        )
            .into_response();
    }
    if request.uri().path().starts_with("/api/")
        && !authorized(headers, request.method(), &state.address)
    {
        return (
            StatusCode::UNAUTHORIZED,
            Json(json!({ "message": "Open the setup link printed by so101 setup." })),
        )
            .into_response();
    }
    let mut response = next.run(request).await;
    let headers = response.headers_mut();
    headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    headers.insert(
        header::REFERRER_POLICY,
        HeaderValue::from_static("no-referrer"),
    );
    headers.insert(
        header::X_CONTENT_TYPE_OPTIONS,
        HeaderValue::from_static("nosniff"),
    );
    headers.insert(
        header::CONTENT_SECURITY_POLICY,
        HeaderValue::from_static(LOCAL_CSP),
    );
    response
}

fn token_matches(candidate: &str, token: &str) -> bool {
    candidate.len() == token.len()
        && candidate
            .bytes()
            .zip(token.bytes())
            .fold(0, |difference, (left, right)| difference | (left ^ right))
            == 0
}

fn authorized(headers: &HeaderMap, method: &Method, address: &ServiceAddress) -> bool {
    if headers
        .get(header::AUTHORIZATION)
        .and_then(|value| value.to_str().ok())
        .and_then(|value| value.strip_prefix("Bearer "))
        .is_some_and(|candidate| token_matches(candidate, &address.token))
    {
        return true;
    }
    if method != Method::GET
        && headers
            .get(header::ORIGIN)
            .and_then(|value| value.to_str().ok())
            != Some(&address.url())
    {
        return false;
    }
    headers
        .get(header::COOKIE)
        .and_then(|value| value.to_str().ok())
        .is_some_and(|value| {
            value.split(';').any(|part| {
                part.trim()
                    .strip_prefix(COOKIE)
                    .and_then(|rest| rest.strip_prefix('='))
                    .is_some_and(|candidate| token_matches(candidate, &address.token))
            })
        })
}

fn presents_launch_token(request: &Request, address: &ServiceAddress) -> bool {
    request.uri().query().is_some_and(|query| {
        query.split('&').any(|pair| {
            pair.strip_prefix(LAUNCH_PARAMETER)
                .and_then(|rest| rest.strip_prefix('='))
                .is_some_and(|candidate| token_matches(candidate, &address.token))
        })
    })
}

async fn asset(State(state): State<HttpState>, request: Request) -> Response {
    let path = request.uri().path();
    let index = matches!(path, "/" | "/motor-ids");
    // Every local account can reach the loopback listener, so the session cookie is issued
    // only to a browser holding the launch token from the operator's private files.
    if index && presents_launch_token(&request, &state.address) {
        let session = format!(
            "{COOKIE}={}; HttpOnly; SameSite=Strict; Path=/",
            state.address.token
        );
        return match (HeaderValue::from_str(&session), HeaderValue::from_str(path)) {
            (Ok(session), Ok(location)) => (
                StatusCode::SEE_OTHER,
                [(header::SET_COOKIE, session), (header::LOCATION, location)],
            )
                .into_response(),
            _ => StatusCode::INTERNAL_SERVER_ERROR.into_response(),
        };
    }
    let name = if index {
        "index.html"
    } else {
        path.trim_start_matches('/')
    };
    #[cfg(embedded_web_assets)]
    let body = ASSETS
        .iter()
        .find(|(key, _)| *key == name)
        .map(|(_, bytes)| Body::from(*bytes));
    #[cfg(not(embedded_web_assets))]
    let body = {
        let root = state.web_root;
        let name = name.to_owned();
        tokio::task::spawn_blocking(move || read_web_asset(&root, &name))
            .await
            .ok()
            .flatten()
            .map(Body::from)
    };
    let Some(body) = body else {
        return StatusCode::NOT_FOUND.into_response();
    };
    let mut response = Response::new(body);
    if let Ok(mime) =
        HeaderValue::from_str(mime_guess::from_path(name).first_or_octet_stream().as_ref())
    {
        response.headers_mut().insert(header::CONTENT_TYPE, mime);
    }
    response
}

#[cfg(not(embedded_web_assets))]
fn read_web_asset(root: &Path, name: &str) -> Option<Vec<u8>> {
    if name.split('/').any(|component| {
        component.is_empty() || component.starts_with('.') || component.contains(['\\', ':'])
    }) {
        return None;
    }
    let root = root.canonicalize().ok()?;
    let path = root.join(name).canonicalize().ok()?;
    if !path.starts_with(&root) || !path.is_file() {
        return None;
    }
    std::fs::read(path).ok()
}

async fn perform<T: Serialize + Send + 'static>(
    state: HttpState,
    operation: impl FnOnce(&mut Application) -> Result<T> + Send + 'static,
) -> HttpResult<Json<T>> {
    let result = tokio::task::spawn_blocking(move || {
        let mut app = state
            .app
            .lock()
            .map_err(|_| anyhow::anyhow!("Setup service lock failed"))?;
        operation(&mut app)
    })
    .await
    .map_err(bad_request)?;
    result
        .map(Json)
        .map_err(|error| bad_request(calibration_error_message(&error)))
}

fn bad_request(error: impl std::fmt::Display) -> HttpError {
    (
        StatusCode::BAD_REQUEST,
        Json(json!({ "message": format!("{error:#}") })),
    )
}

async fn action(
    State(state): State<HttpState>,
    JsonRequest(action): JsonRequest<Action>,
) -> HttpResult<impl IntoResponse> {
    perform(state, move |app| app.act(action)).await
}

async fn view(State(state): State<HttpState>) -> HttpResult<impl IntoResponse> {
    perform(state, |app| app.view()).await
}

async fn controllers(State(state): State<HttpState>) -> HttpResult<impl IntoResponse> {
    perform(state, |app| app.controllers()).await
}

async fn motor_id_options() -> HttpResult<Json<Value>> {
    let ports = tokio::task::spawn_blocking(programming_ports)
        .await
        .map_err(bad_request)?
        .map_err(bad_request)?;
    Ok(Json(json!({ "motors": follower_motors(), "ports": ports })))
}

async fn program_motor(
    State(state): State<HttpState>,
    JsonRequest(request): JsonRequest<ProgramMotor>,
) -> HttpResult<impl IntoResponse> {
    perform(state, move |app| {
        Ok(json!({ "motor_id": app.program(&request)? }))
    })
    .await
}

async fn reset(
    State(state): State<HttpState>,
    JsonRequest(request): JsonRequest<ResetRequest>,
) -> HttpResult<impl IntoResponse> {
    perform(state, move |app| Ok(json!({ "backups": app.standalone_reset(&request.serial, request.motor_id, request.confirmed)? }))).await
}

async fn events(State(mut state): State<HttpState>) -> impl IntoResponse {
    // The cached sample may predate the action that caused this connection.
    // Wait for the next sample, including when EventSource reconnects itself.
    state.updates.borrow_and_update();
    let stream = WatchStream::from_changes(state.updates).map(|update| {
        Ok::<_, Infallible>(Event::default().event(update.event).data(update.payload))
    });
    Sse::new(stream).keep_alive(KeepAlive::default())
}

pub struct Client {
    agent: ureq::Agent,
    address: ServiceAddress,
}

impl Client {
    pub fn connect(directory: &ServiceDirectory) -> Result<Self> {
        directory
            .running_client()?
            .context("Start so101 setup --no-browser in another terminal")
    }

    pub fn new(address: ServiceAddress) -> Self {
        let agent = ureq::Agent::config_builder()
            .http_status_as_error(false)
            .proxy(None)
            .max_redirects(0)
            .timeout_connect(Some(Duration::from_secs(2)))
            .timeout_global(Some(Duration::from_secs(90)))
            .build()
            .into();
        Self { agent, address }
    }

    pub fn get(&self, path: &str) -> Result<Value> {
        let response = self
            .agent
            .get(format!("{}{path}", self.address.url()))
            .header(
                header::AUTHORIZATION,
                format!("Bearer {}", self.address.token),
            )
            .call()
            .context("Cannot reach the local setup service. Start so101 setup --no-browser.")?;
        Self::response(response)
    }

    pub fn post(&self, path: &str, request: &impl Serialize) -> Result<Value> {
        let response = self
            .agent
            .post(format!("{}{path}", self.address.url()))
            .header(
                header::AUTHORIZATION,
                format!("Bearer {}", self.address.token),
            )
            .send_json(request)
            .context("Cannot reach the local setup service. Start so101 setup --no-browser.")?;
        Self::response(response)
    }

    fn response(mut response: ureq::http::Response<ureq::Body>) -> Result<Value> {
        let status = response.status();
        let payload: Value = response
            .body_mut()
            .read_json()
            .with_context(|| format!("Invalid setup service response ({status})"))?;
        ensure!(
            status.is_success(),
            "{}",
            payload["message"]
                .as_str()
                .unwrap_or("Setup request rejected")
        );
        Ok(payload)
    }

    pub fn act(&self, action: &Action) -> Result<Value> {
        self.post("/api/action", action)
    }
}

pub fn resolve_directory(path: Option<&Path>) -> Result<PathBuf> {
    path.map_or_else(hebbian_so101::setup::default_arm_config_directory, |path| {
        Ok(path.to_path_buf())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn event_connections_wait_for_samples_newer_than_the_cached_view() -> Result<()> {
        let scratch = tempfile::tempdir()?;
        let app = Application::new(
            scratch.path().join("setup"),
            scratch.path().join("lerobot"),
            hebbian_so101::setup::ModelVariant::SoftGripperCamera,
            false,
        )?;
        let (publish, updates) = watch::channel(Update {
            event: "view",
            payload: json!({"position_radians": 0}).to_string(),
        });
        let state = HttpState {
            address: ServiceAddress {
                port: 0,
                token: String::new(),
            },
            app: Arc::new(Mutex::new(app)),
            updates,
            #[cfg(not(embedded_web_assets))]
            web_root: Arc::from(scratch.path()),
        };

        // Reproduce both a post-action connection and a subsequent automatic
        // reconnect. Neither may replay a cached pre-connection pose or error.
        for position in [1, 2] {
            let response = events(State(state.clone())).await.into_response();
            let mut body = response.into_body().into_data_stream();
            {
                let next = body.next();
                tokio::pin!(next);
                let waker = std::task::Waker::noop();
                let mut context = std::task::Context::from_waker(waker);
                assert!(
                    matches!(
                        std::future::Future::poll(next.as_mut(), &mut context),
                        std::task::Poll::Pending
                    ),
                    "A new event stream replayed the cached sample"
                );
            }
            let payload = json!({"position_radians": position}).to_string();
            publish.send_replace(Update {
                event: "view",
                payload: payload.clone(),
            });
            let frame = tokio::time::timeout(Duration::from_secs(1), body.next())
                .await?
                .context("The event stream closed before the fresh sample")??;
            let frame = std::str::from_utf8(&frame)?;
            assert!(frame.contains("event: view"));
            assert!(frame.contains(&payload));
            publish.send_replace(Update {
                event: "view-error",
                payload: json!({"message": "previous sample failed"}).to_string(),
            });
        }
        Ok(())
    }

    fn raw_get(host: &str, address: &ServiceAddress, path: &str) -> Result<String> {
        use std::io::{Read, Write as _};

        let mut stream =
            std::net::TcpStream::connect((std::net::Ipv4Addr::LOCALHOST, address.port))?;
        write!(
            stream,
            "GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n"
        )?;
        stream.set_read_timeout(Some(Duration::from_secs(2)))?;
        let mut response = [0; 4096];
        let length = stream.read(&mut response)?;
        Ok(String::from_utf8_lossy(&response[..length]).into_owned())
    }

    fn open_browser_session(browser: &ureq::Agent, address: &ServiceAddress) -> Result<String> {
        let mut page = browser.get(format!("{}/", address.url())).call()?;
        assert_eq!(page.status(), StatusCode::OK);
        assert!(page.headers().get(header::SET_COOKIE).is_none());
        let document = page.body_mut().read_to_string()?;
        assert!(document.contains("<title>Hebbian Robotics SO-101</title>"));
        let motor_ids_page = browser.get(format!("{}/motor-ids", address.url())).call()?;
        assert_eq!(motor_ids_page.status(), StatusCode::OK);
        assert!(motor_ids_page.headers().get(header::SET_COOKIE).is_none());
        let guessed = browser
            .get(format!("{}/?{LAUNCH_PARAMETER}=guess", address.url()))
            .call()?;
        assert!(guessed.headers().get(header::SET_COOKIE).is_none());

        let rejected = browser.get(format!("{}/api/state", address.url())).call()?;
        assert_eq!(rejected.status(), StatusCode::UNAUTHORIZED);
        let rejected = browser
            .post(format!("{}/api/action", address.url()))
            .header(header::ORIGIN, address.url())
            .send_json(&Action::Disconnect)?;
        assert_eq!(rejected.status(), StatusCode::UNAUTHORIZED);

        let launch = browser.get(address.launch_url()).call()?;
        assert_eq!(launch.status(), StatusCode::SEE_OTHER);
        assert_eq!(launch.headers()[header::REFERRER_POLICY], "no-referrer");
        assert_eq!(
            launch
                .headers()
                .get(header::LOCATION)
                .map(HeaderValue::as_bytes),
            Some(b"/".as_slice())
        );
        let cookie = launch
            .headers()
            .get(header::SET_COOKIE)
            .context("No browser session")?
            .to_str()?
            .split(';')
            .next()
            .context("Invalid cookie")?
            .to_owned();
        Ok(cookie)
    }

    fn assert_rejected_actions_are_explained(client: &Client) -> Result<()> {
        let duplicate_mapping = client.post(
            "/api/action",
            &json!({
                "action": "map_motor_ids",
                "motor_ids": {
                    "shoulder_pan": 1,
                    "shoulder_lift": 2,
                    "elbow_flex": 3,
                    "wrist_flex": 4,
                    "wrist_roll": 5,
                    "gripper": 5,
                },
            }),
        );
        let error = duplicate_mapping
            .err()
            .context("The service accepted a duplicate motor mapping")?;
        assert_eq!(
            error.to_string(),
            "Motor mapping must use IDs 1-6 exactly once"
        );

        let rejected_save = client.act(&Action::Save {
            model_verified: true,
            review_revision: 0,
        });
        let error = rejected_save
            .err()
            .context("The service accepted a save without an arm")?;
        assert!(error.to_string().contains("Connect an arm first"));
        Ok(())
    }

    #[cfg(not(embedded_web_assets))]
    #[test]
    fn web_assets_cannot_escape_their_root() -> Result<()> {
        let scratch = tempfile::tempdir()?;
        let root = scratch.path().join("web");
        std::fs::create_dir_all(root.join("nested"))?;
        std::fs::write(root.join("index.html"), "public")?;
        std::fs::write(scratch.path().join("secret.txt"), "secret")?;
        assert_eq!(
            read_web_asset(&root, "index.html"),
            Some(b"public".to_vec())
        );
        for name in [
            "../secret.txt",
            "nested/../../secret.txt",
            ".hidden",
            "nested//index.html",
            "nested\\index.html",
        ] {
            assert_eq!(read_web_asset(&root, name), None, "served {name}");
        }
        Ok(())
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn browser_ui_and_cli_share_a_local_server() -> Result<()> {
        let scratch = tempfile::tempdir()?;
        let directory = ServiceDirectory(scratch.path().to_owned());
        let app = Application::new(
            scratch.path().join("setup"),
            scratch.path().join("lerobot"),
            hebbian_so101::setup::ModelVariant::SoftGripperCamera,
            false,
        )?;
        let server_directory = ServiceDirectory(directory.0.clone());
        let server = tokio::spawn(async move {
            let _lock = server_directory.lock()?;
            serve(app, &server_directory, 0, true).await
        });
        let result = async {
            let address = tokio::time::timeout(Duration::from_secs(5), async {
                loop {
                    if let Some(address) = directory.address()? {
                        return Ok::<_, anyhow::Error>(address);
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            })
            .await??;
            let client = Client::connect(&directory)?;
            let launch_page = std::fs::read_to_string(directory.launch_page())?;
            assert!(launch_page.contains(&address.launch_url()));
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                for private in [directory.endpoint(), directory.launch_page()] {
                    let mode = std::fs::metadata(private)?.permissions().mode();
                    assert_eq!(mode & 0o077, 0, "service files must be owner-only");
                }
            }
            tokio::task::spawn_blocking(move || {
                let browser = ureq::Agent::config_builder()
                    .proxy(None)
                    .http_status_as_error(false)
                    .max_redirects(0)
                    .timeout_global(Some(Duration::from_secs(5)))
                    .build()
                    .new_agent();
                let model = browser
                    .get(format!("{}/robot/so101/robot.urdf", address.url()))
                    .call()?;
                assert_eq!(model.status(), StatusCode::OK);
                let cookie = open_browser_session(&browser, &address)?;
                let mut browser_state = browser
                    .get(format!("{}/api/state", address.url()))
                    .header(header::COOKIE, &cookie)
                    .call()?;
                assert_eq!(browser_state.status(), StatusCode::OK);
                let browser_state: Value = browser_state.body_mut().read_json()?;
                let terminal_state = client.get("/api/state")?;
                assert_eq!(terminal_state["stage"], "disconnected");
                assert_eq!(terminal_state["stage"], browser_state["stage"]);
                let cross_origin_action = browser
                    .post(format!("{}/api/action", address.url()))
                    .header(header::COOKIE, &cookie)
                    .header(header::ORIGIN, "https://other.example")
                    .send_json(&Action::Disconnect)?;
                assert_eq!(cross_origin_action.status(), StatusCode::UNAUTHORIZED);
                for (header_name, value) in [
                    (header::AUTHORIZATION, "Bearer wrong-token"),
                    (header::COOKIE, "so101_session=wrong-token"),
                ] {
                    let rejected = browser
                        .get(format!("{}/api/state", address.url()))
                        .header(header_name, value)
                        .call()?;
                    assert_eq!(rejected.status(), StatusCode::UNAUTHORIZED);
                }
                let wrong_host = raw_get(&format!("localhost:{}", address.port), &address, "/")?;
                assert!(
                    wrong_host.starts_with("HTTP/1.1 403"),
                    "wrong host was not rejected: {}",
                    wrong_host.lines().next().unwrap_or_default()
                );
                let unknown_action = browser
                    .post(format!("{}/api/action", address.url()))
                    .header(header::COOKIE, &cookie)
                    .header(header::ORIGIN, address.url())
                    .send_json(serde_json::json!({"action": "enable_torque"}))?;
                assert_eq!(unknown_action.status(), StatusCode::UNPROCESSABLE_ENTITY);
                assert_rejected_actions_are_explained(&client)?;
                Ok::<_, anyhow::Error>(())
            })
            .await?
        }
        .await;
        server.abort();
        let _ = server.await;
        result
    }
}
