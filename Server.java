import com.sun.net.httpserver.HttpServer;
import com.sun.net.httpserver.HttpHandler;
import com.sun.net.httpserver.HttpExchange;

import java.io.*;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.Executors;

/**
 * Server.java — HTTP server exposing the synthesis backend over JSON.
 *
 * Endpoints:
 *   POST /synthesize   — returns mechanisms with full mech params + curves
 *   GET  /pose         — query params: mechIdx, theta
 *   GET  /*            — static file server from ./frontend/
 */
public class Server {

    private static List<ModelClasses.SynthResult> lastResults = new ArrayList<>();

    public static void main(String[] args) throws Exception {
        int port = 8080;
        HttpServer server = HttpServer.create(new InetSocketAddress(port), 0);
        server.createContext("/synthesize", new SynthesizeHandler());
        server.createContext("/pose",        new PoseHandler());
        server.createContext("/",            new StaticHandler());
        server.setExecutor(Executors.newFixedThreadPool(4));
        server.start();
        System.out.println("Server running at http://localhost:" + port);
        System.out.println("Open frontend/index.html in a browser.");
    }

    // ── POST /synthesize ─────────────────────────────────────────────────

    static class SynthesizeHandler implements HttpHandler {
        @Override public void handle(HttpExchange ex) throws IOException {
            addCorsHeaders(ex);
            if ("OPTIONS".equalsIgnoreCase(ex.getRequestMethod())) { ex.sendResponseHeaders(204,-1); return; }
            if (!"POST".equalsIgnoreCase(ex.getRequestMethod())) { sendError(ex,405,"Method Not Allowed"); return; }

            String body = readBody(ex);
            List<ModelClasses.Pt> points;
            try { points = parsePoints(body); }
            catch (Exception e) { sendError(ex,400,"Bad JSON: "+e.getMessage()); return; }

            if (points.size()<4||points.size()>5) { sendError(ex,400,"Provide 4 or 5 precision points."); return; }

            System.out.printf("Synthesizing %d-point problem...%n", points.size());
            long t0=System.currentTimeMillis();
            List<ModelClasses.SynthResult> results = MechanismAPI.generateMechanisms(points);
            lastResults = results;
            System.out.printf("Done in %d ms — %d mechanisms%n", System.currentTimeMillis()-t0, results.size());

            sendJson(ex, 200, buildSynthesizeResponse(results));
        }
    }

    // ── GET /pose?mechIdx=0&theta=1.57 ───────────────────────────────────

    static class PoseHandler implements HttpHandler {
        @Override public void handle(HttpExchange ex) throws IOException {
            addCorsHeaders(ex);
            if ("OPTIONS".equalsIgnoreCase(ex.getRequestMethod())) { ex.sendResponseHeaders(204,-1); return; }
            Map<String,String> params = parseQuery(ex.getRequestURI().getQuery());
            int idx       = Integer.parseInt(params.getOrDefault("mechIdx","0"));
            double theta  = Double.parseDouble(params.getOrDefault("theta","0"));
            if (idx<0||idx>=lastResults.size()) { sendError(ex,404,"Mechanism index out of range."); return; }
            ModelClasses.SynthResult r = lastResults.get(idx);
            ModelClasses.Pose p = MechanismAPI.getPose(r.mech, theta);
            double cg=Math.cos(r.mech.gamma), sg=Math.sin(r.mech.gamma);
            StringBuilder sb=new StringBuilder("{");
            sb.append("\"ok\":").append(p.ok).append(",");
            if (p.ok) {
                sb.append("\"A\":").append(ptJson(p.A)).append(",");
                sb.append("\"B\":").append(ptJson(p.B)).append(",");
                sb.append("\"P\":").append(ptJson(p.P)).append(",");
                sb.append("\"O2\":").append(ptJson(new ModelClasses.Pt(r.mech.x0,r.mech.y0))).append(",");
                sb.append("\"O4\":").append(ptJson(new ModelClasses.Pt(r.mech.x0+cg*r.mech.g, r.mech.y0+sg*r.mech.g)));
            } else { sb.append("\"error\":\"linkage cannot reach theta\""); }
            sb.append("}");
            sendJson(ex, 200, sb.toString());
        }
    }

    // ── Static file server ───────────────────────────────────────────────

    static class StaticHandler implements HttpHandler {
        @Override public void handle(HttpExchange ex) throws IOException {
            addCorsHeaders(ex);
            String path = ex.getRequestURI().getPath();
            if ("/".equals(path)) path="/index.html";
            File f=new File("frontend"+path);
            if (!f.exists()||f.isDirectory()) { sendError(ex,404,"Not found: "+path); return; }
            byte[] data=java.nio.file.Files.readAllBytes(f.toPath());
            ex.getResponseHeaders().set("Content-Type", contentType(path));
            ex.sendResponseHeaders(200,data.length);
            ex.getResponseBody().write(data);
            ex.getResponseBody().close();
        }
        String contentType(String p){
            if(p.endsWith(".html")) return "text/html; charset=utf-8";
            if(p.endsWith(".css"))  return "text/css; charset=utf-8";
            if(p.endsWith(".js"))   return "application/javascript; charset=utf-8";
            return "application/octet-stream";
        }
    }

    // ── JSON builder ─────────────────────────────────────────────────────

    static String buildSynthesizeResponse(List<ModelClasses.SynthResult> results) {
        StringBuilder sb=new StringBuilder("{\"mechanisms\":[");
        for (int i=0;i<results.size();i++) {
            if (i>0) sb.append(",");
            ModelClasses.SynthResult r=results.get(i);
            double cg=Math.cos(r.mech.gamma), sg=Math.sin(r.mech.gamma);
            sb.append("{");
            sb.append("\"label\":").append(jsonString(r.label)).append(",");
            sb.append("\"rmse\":").append(r.rmse).append(",");
            sb.append("\"maxError\":").append(r.maxErr).append(",");

            // Compact link lengths (backward compat)
            sb.append("\"links\":{\"g\":").append(r.mech.g)
              .append(",\"a\":").append(r.mech.a)
              .append(",\"b\":").append(r.mech.b)
              .append(",\"c\":").append(r.mech.c).append("},");

            // Full mechanism parameters — needed by frontend for exact kinematics & tuning
            sb.append("\"mech\":{");
            sb.append("\"g\":").append(r.mech.g).append(",");
            sb.append("\"a\":").append(r.mech.a).append(",");
            sb.append("\"b\":").append(r.mech.b).append(",");
            sb.append("\"c\":").append(r.mech.c).append(",");
            sb.append("\"ux\":").append(r.mech.ux).append(",");
            sb.append("\"uy\":").append(r.mech.uy).append(",");
            sb.append("\"x0\":").append(r.mech.x0).append(",");
            sb.append("\"y0\":").append(r.mech.y0).append(",");
            sb.append("\"gamma\":").append(r.mech.gamma).append(",");
            sb.append("\"theta\":[");
            if (r.mech.theta!=null) {
                for (int j=0;j<r.mech.theta.length;j++) {
                    if (j>0) sb.append(",");
                    sb.append(r.mech.theta[j]);
                }
            }
            sb.append("]},");

            // Pivot world-frame positions
            sb.append("\"O2\":").append(ptJson(new ModelClasses.Pt(r.mech.x0,r.mech.y0))).append(",");
            sb.append("\"O4\":").append(ptJson(new ModelClasses.Pt(r.mech.x0+cg*r.mech.g, r.mech.y0+sg*r.mech.g))).append(",");

            // Theta bounds for animation
            if (r.mech.theta!=null&&r.mech.theta.length>0) {
                double[] bounds=SynthesisEngine.curveThetaBounds(r.mech);
                sb.append("\"thetaStart\":").append(bounds[0]).append(",");
                sb.append("\"thetaEnd\":").append(bounds[1]).append(",");
            }

            // Fitted precision-point positions
            sb.append("\"fitted\":[");
            for (int j=0;j<r.fitted.size();j++) { if (j>0) sb.append(","); sb.append(ptJson(r.fitted.get(j))); }
            sb.append("],");

            // Coupler curve
            sb.append("\"curve\":[");
            for (int j=0;j<r.curve.size();j++) { if (j>0) sb.append(","); sb.append(ptJson(r.curve.get(j))); }
            sb.append("]}");
        }
        sb.append("]}");
        return sb.toString();
    }

    static String ptJson(ModelClasses.Pt p) {
        if (p==null||Double.isNaN(p.x())||Double.isNaN(p.y())) return "{\"x\":null,\"y\":null}";
        return String.format("{\"x\":%.6f,\"y\":%.6f}",p.x(),p.y());
    }
    static String jsonString(String s) {
        if (s==null) return "null";
        return "\""+s.replace("\\","\\\\").replace("\"","\\\"")+"\"";
    }

    // ── JSON parser ──────────────────────────────────────────────────────

    static List<ModelClasses.Pt> parsePoints(String json) {
        List<ModelClasses.Pt> pts=new ArrayList<>();
        int arrStart=json.indexOf('['), arrEnd=json.lastIndexOf(']');
        if (arrStart<0||arrEnd<0) throw new RuntimeException("No array found");
        String arr=json.substring(arrStart+1,arrEnd);
        int depth=0,start=-1;
        for (int i=0;i<arr.length();i++) {
            char ch=arr.charAt(i);
            if (ch=='{') { depth++; if (depth==1) start=i; }
            else if (ch=='}') {
                depth--;
                if (depth==0&&start>=0) { pts.add(parsePt(arr.substring(start,i+1))); start=-1; }
            }
        }
        return pts;
    }
    static ModelClasses.Pt parsePt(String obj) {
        return new ModelClasses.Pt(extractDouble(obj,"x"), extractDouble(obj,"y"));
    }
    static double extractDouble(String json, String key) {
        String k="\""+key+"\""; int ki=json.indexOf(k);
        if (ki<0) throw new RuntimeException("Missing key: "+key);
        int colon=json.indexOf(':',ki); int i=colon+1;
        while (i<json.length()&&(json.charAt(i)==' '||json.charAt(i)=='\t')) i++;
        int j=i;
        while (j<json.length()&&"0123456789.-+eE".indexOf(json.charAt(j))>=0) j++;
        return Double.parseDouble(json.substring(i,j));
    }

    // ── Utilities ────────────────────────────────────────────────────────

    static String readBody(HttpExchange ex) throws IOException {
        ByteArrayOutputStream baos=new ByteArrayOutputStream();
        byte[] buf=new byte[4096]; int n;
        while ((n=ex.getRequestBody().read(buf))!=-1) baos.write(buf,0,n);
        return baos.toString(StandardCharsets.UTF_8);
    }
    static void sendJson(HttpExchange ex, int status, String json) throws IOException {
        byte[] bytes=json.getBytes(StandardCharsets.UTF_8);
        ex.getResponseHeaders().set("Content-Type","application/json; charset=utf-8");
        ex.sendResponseHeaders(status,bytes.length);
        ex.getResponseBody().write(bytes); ex.getResponseBody().close();
    }
    static void sendError(HttpExchange ex, int status, String msg) throws IOException {
        sendJson(ex,status,"{\"error\":"+jsonString(msg)+"}");
    }
    static void addCorsHeaders(HttpExchange ex) {
        ex.getResponseHeaders().set("Access-Control-Allow-Origin","*");
        ex.getResponseHeaders().set("Access-Control-Allow-Methods","GET, POST, OPTIONS");
        ex.getResponseHeaders().set("Access-Control-Allow-Headers","Content-Type");
    }
    static Map<String,String> parseQuery(String query) {
        Map<String,String> m=new LinkedHashMap<>();
        if (query==null||query.isEmpty()) return m;
        for (String part:query.split("&")) { String[] kv=part.split("=",2); if (kv.length==2) m.put(kv[0],kv[1]); }
        return m;
    }
}
