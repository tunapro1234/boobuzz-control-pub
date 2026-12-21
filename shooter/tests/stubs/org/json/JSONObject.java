package org.json;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Minimal standalone test stub for Android org.json.JSONObject.
 * Supports flat JSON objects with doubles, booleans, strings, and nulls so FsaShooter.Config
 * JSON serialization and round-trip tests run with plain JDK (zero external dependencies).
 */
public class JSONObject {
    private final Map<String, Object> map = new LinkedHashMap<>();

    public JSONObject() { }

    public JSONObject(String json) {
        if (json == null) throw new IllegalArgumentException("null JSON");
        Parser p = new Parser(json);
        p.parseObject(this.map);
    }

    public JSONObject put(String name, double value) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Non-finite double: " + value);
        map.put(name, value);
        return this;
    }

    public JSONObject put(String name, boolean value) {
        map.put(name, value);
        return this;
    }

    public JSONObject put(String name, Object value) {
        map.put(name, value);
        return this;
    }

    public double optDouble(String name, double fallback) {
        Object v = map.get(name);
        if (v instanceof Number) return ((Number) v).doubleValue();
        if (v instanceof String) {
            try { return Double.parseDouble((String) v); } catch (NumberFormatException ignored) { }
        }
        return fallback;
    }

    public boolean optBoolean(String name, boolean fallback) {
        Object v = map.get(name);
        if (v instanceof Boolean) return (Boolean) v;
        if (v instanceof String) {
            if ("true".equalsIgnoreCase((String) v)) return true;
            if ("false".equalsIgnoreCase((String) v)) return false;
        }
        return fallback;
    }

    @Override
    public String toString() {
        return toString(0);
    }

    public String toString(int indentSpaces) {
        StringBuilder sb = new StringBuilder();
        sb.append('{');
        boolean first = true;
        String pad = indentSpaces > 0 ? spaces(indentSpaces) : "";
        for (Map.Entry<String, Object> e : map.entrySet()) {
            if (!first) sb.append(',');
            first = false;
            if (indentSpaces > 0) sb.append('\n').append(pad);
            appendQuoted(sb, e.getKey());
            sb.append(indentSpaces > 0 ? ": " : ":");
            Object val = e.getValue();
            if (val == null) {
                sb.append("null");
            } else if (val instanceof Boolean || val instanceof Number) {
                sb.append(val.toString());
            } else {
                appendQuoted(sb, val.toString());
            }
        }
        if (indentSpaces > 0 && !map.isEmpty()) sb.append('\n');
        sb.append('}');
        return sb.toString();
    }

    private static String spaces(int n) {
        StringBuilder sb = new StringBuilder(n);
        for (int i = 0; i < n; i++) sb.append(' ');
        return sb.toString();
    }

    private static void appendQuoted(StringBuilder sb, String s) {
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '"' || c == '\\') sb.append('\\').append(c);
            else if (c == '\n') sb.append("\\n");
            else if (c == '\r') sb.append("\\r");
            else if (c == '\t') sb.append("\\t");
            else sb.append(c);
        }
        sb.append('"');
    }

    private static final class Parser {
        private final String s;
        private int pos;

        Parser(String s) { this.s = s; }

        void parseObject(Map<String, Object> out) {
            skipWs();
            expect('{');
            skipWs();
            if (peek('}')) { pos++; return; }
            while (true) {
                skipWs();
                String key = parseString();
                skipWs();
                expect(':');
                skipWs();
                Object val = parseValue();
                out.put(key, val);
                skipWs();
                if (peek(',')) { pos++; continue; }
                expect('}');
                break;
            }
        }

        private Object parseValue() {
            if (pos >= s.length()) throw new IllegalArgumentException("Unexpected end of JSON");
            char c = s.charAt(pos);
            if (c == '"') return parseString();
            if (s.startsWith("true", pos)) { pos += 4; return Boolean.TRUE; }
            if (s.startsWith("false", pos)) { pos += 5; return Boolean.FALSE; }
            if (s.startsWith("null", pos)) { pos += 4; return null; }
            return parseNumber();
        }

        private String parseString() {
            expect('"');
            StringBuilder sb = new StringBuilder();
            while (pos < s.length()) {
                char c = s.charAt(pos++);
                if (c == '"') return sb.toString();
                if (c == '\\') {
                    if (pos >= s.length()) throw new IllegalArgumentException("Bad escape");
                    char e = s.charAt(pos++);
                    if (e == 'n') sb.append('\n');
                    else if (e == 'r') sb.append('\r');
                    else if (e == 't') sb.append('\t');
                    else sb.append(e);
                } else {
                    sb.append(c);
                }
            }
            throw new IllegalArgumentException("Unterminated string");
        }

        private Double parseNumber() {
            int start = pos;
            while (pos < s.length()) {
                char c = s.charAt(pos);
                if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
                    pos++;
                } else {
                    break;
                }
            }
            return Double.parseDouble(s.substring(start, pos));
        }

        private void skipWs() {
            while (pos < s.length() && Character.isWhitespace(s.charAt(pos))) pos++;
        }

        private boolean peek(char c) {
            return pos < s.length() && s.charAt(pos) == c;
        }

        private void expect(char c) {
            if (pos >= s.length() || s.charAt(pos) != c) {
                throw new IllegalArgumentException("Expected '" + c + "' at " + pos);
            }
            pos++;
        }
    }
}
