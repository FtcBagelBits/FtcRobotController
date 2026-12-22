package bob;

import java.util.Collection;
import java.util.StringJoiner;

/** One JSON object with named fields, in the order they were added. The browser reads the same
 * names. Text comes from our own labels, so nothing here needs escaping. */
final class Json {
    private final StringJoiner fields = new StringJoiner(",", "{", "}");

    /** Numbers, booleans, null and nested Json are written as they are. Text gets quotes. */
    Json put(String name, Object value) {
        fields.add("\"" + name + "\":" + (value instanceof String ? "\"" + value + "\"" : value));
        return this;
    }

    /** Text that is already JSON, so put() must not add quotes. */
    record Raw(String text) {
        @Override public String toString() { return text; }
    }

    static Raw numbers(double... values) {
        var out = new StringJoiner(",", "[", "]");
        for (double value : values) out.add(Double.toString(value));
        return new Raw(out.toString());
    }

    static Raw list(Collection<?> items) {
        var out = new StringJoiner(",", "[", "]");
        for (Object item : items) out.add(item.toString());
        return new Raw(out.toString());
    }

    @Override public String toString() { return fields.toString(); }
}
