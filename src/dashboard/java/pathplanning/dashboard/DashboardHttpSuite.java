package pathplanning.dashboard;

import java.io.InputStream;
import java.net.Socket;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.time.Duration;
import static pathplanning.dashboard.JsonSupport.*;

/** Local HTTP/security smoke. Run only in the authorized loopback test lane; exits its own server. */
public final class DashboardHttpSuite {
    private static int passed;
    private DashboardHttpSuite() {}
    public static void main(String[] args) throws Exception {
        StudioSuite.run();
        int port = args.length == 0 ? 18086 : Integer.parseInt(args[0]);
        try (DashboardServer server = new DashboardServer(port)) {
            server.start(); HttpClient client = HttpClient.newBuilder().connectTimeout(Duration.ofSeconds(3)).build();
            String base = "http://127.0.0.1:" + port;
            check(send(client, request(base+"/api/state?mode=live", null)).statusCode() == 200, "loopback state");
            check(send(client, request(base+"/api/sandbox/plan", "{}").header("Origin", "https://foreign.example")).statusCode() == 403, "foreign Origin");
            check(send(client, request(base+"/api/sandbox/plan", "{}").header("Sec-Fetch-Site", "same-site")).statusCode() == 403, "same-site mutation");
            check(send(client,request(base+"/studio",null)).statusCode()==200,"Studio HTML");
            check(send(client,request(base+"/studio-monitor.js",null)).statusCode()==200,"read-only monitor");
            check(send(client,request(base+"/decision-demo.txt",null)).statusCode()==200,"desktop decision example");
            check(send(client,request(base+"/api/studio/info",null)).statusCode()==200,"Studio info");
            check(send(client,request(base+"/api/studio/ingest","{}").header("Origin",base)).statusCode()==403,"no robot ingest from browser");
            check(send(client,request(base+"/api/studio/ingest","{}").header("Sec-Fetch-Mode","cors")).statusCode()==403,"no fetch robot ingest");
            check(send(client,request(base+"/api/studio/decode","{\"packets\":[\"QQ==\"]}")).statusCode()==400,"no truncated packet");
            check(send(client,request(base+"/api/studio/solve","{}")).statusCode()==400,"empty scene rejected");
            check(send(client,request(base+"/api/studio/robot",null)).body().contains("false"),"no synthetic robot default");
            String frame = MAPPER.writeValueAsString(wire(SyntheticMockProducer.sample("http", 1, 0, 1_000_000, 1, .5)));
            check(send(client, request(base+"/api/live/ingest", frame).header("Origin", base)).statusCode() == 403, "browser live ingest");
            check(send(client, request(base+"/api/live/ingest", frame).header("Sec-Fetch-Mode", "cors")).statusCode() == 403, "fetch live ingest");
            check(send(client, request(base+"/api/live/ingest", frame)).statusCode() == 200, "CLI synthetic ingest");
            check(send(client, request(base+"/api/sandbox/plan", "{\"budget_ms\":250,\"budget_ms\":1}")).statusCode() == 400, "duplicate keys");
            check(send(client, request(base+"/api/sandbox/plan", "{} {}" )).statusCode() == 400, "trailing JSON");
            check(send(client, request(base+"/api/sandbox/plan", " ".repeat(65537))).statusCode() == 413, "raw body limit");
            check(send(client, request(base+"/api/sandbox/cancel", "{}" )).statusCode() == 200, "cancel route");
            try (Socket socket = new Socket("127.0.0.1", port)) {
                socket.setSoTimeout(4000);
                socket.getOutputStream().write(("GET /api/state HTTP/1.1\r\nHost:foreign.example:"+port+"\r\nConnection:close\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
                String first = new String(socket.getInputStream().readNBytes(40), StandardCharsets.US_ASCII);
                check(first.contains("403"), "DNS-rebinding Host");
            }
            try (Socket socket = new Socket("127.0.0.1", port)) {
                socket.setSoTimeout(4500); long began = System.nanoTime();
                socket.getOutputStream().write(("POST /api/sandbox/plan HTTP/1.1\r\nHost:127.0.0.1:"+port+"\r\nContent-Type:application/json\r\nContent-Length:10\r\n\r\n{").getBytes(StandardCharsets.US_ASCII));
                int read = socket.getInputStream().read();
                check(read == -1 && (System.nanoTime()-began) < 4_000_000_000L, "slow body deadline");
            }
        }
        System.out.println("DashboardHttpSuite PASS " + passed + " loopback checks");
    }
    private static HttpRequest.Builder request(String uri, String body) {
        HttpRequest.Builder request = HttpRequest.newBuilder(URI.create(uri)).timeout(Duration.ofSeconds(4));
        return body == null ? request.GET() : request.header("Content-Type", "application/json").POST(HttpRequest.BodyPublishers.ofString(body));
    }
    private static HttpResponse<String> send(HttpClient client, HttpRequest.Builder request) throws Exception { return client.send(request.build(), HttpResponse.BodyHandlers.ofString()); }
    private static void check(boolean condition, String name) { if (!condition) throw new AssertionError(name); passed++; }
}
