package org.team2102.pathplannerext;

import java.util.List;

/**
 * The arguments of a parameterized named command in a PathPlanner auto, e.g. the "3.0" in
 * {@code Block(3.0)}. Arguments are separated by commas and trimmed.
 * <p>
 * The getters throw {@link IllegalArgumentException} with a clear message for a missing or badly
 * formatted argument; the auto loader reports it as a Driver Station error naming the auto and the
 * command, and skips that command.
 */
public final class NamedCommandArgs {
    private final String m_autoName;
    private final String m_commandName;
    private final List<String> m_args;

    NamedCommandArgs(String autoName, String commandName, List<String> args) {
        m_autoName = autoName;
        m_commandName = commandName;
        m_args = List.copyOf(args);
    }

    /** Number of arguments given. */
    public int size() {
        return m_args.size();
    }

    /** True if argument {@code index} (0-based) was given. */
    public boolean has(int index) {
        return index < m_args.size() && !m_args.get(index).isEmpty();
    }

    /** Argument {@code index} as text. */
    public String getString(int index) {
        if (!has(index)) {
            throw error("is missing argument " + (index + 1));
        }
        return m_args.get(index);
    }

    /** Argument {@code index} as text, or {@code defaultValue} if not given. */
    public String getString(int index, String defaultValue) {
        return has(index) ? m_args.get(index) : defaultValue;
    }

    /** Argument {@code index} as a number. */
    public double getDouble(int index) {
        String text = getString(index);
        try {
            return Double.parseDouble(text);
        } catch (NumberFormatException ex) {
            throw error("argument " + (index + 1) + " \"" + text + "\" is not a number");
        }
    }

    /** Argument {@code index} as a number, or {@code defaultValue} if not given. */
    public double getDouble(int index, double defaultValue) {
        return has(index) ? getDouble(index) : defaultValue;
    }

    /** Argument {@code index} as a whole number. */
    public int getInt(int index) {
        String text = getString(index);
        try {
            return Integer.parseInt(text);
        } catch (NumberFormatException ex) {
            throw error("argument " + (index + 1) + " \"" + text + "\" is not a whole number");
        }
    }

    /** Argument {@code index} as a whole number, or {@code defaultValue} if not given. */
    public int getInt(int index, int defaultValue) {
        return has(index) ? getInt(index) : defaultValue;
    }

    /** Argument {@code index} as true/false (also accepts yes/no, on/off, 1/0). */
    public boolean getBoolean(int index) {
        String text = getString(index).toLowerCase();
        return switch (text) {
            case "true", "yes", "on", "1" -> true;
            case "false", "no", "off", "0" -> false;
            default -> throw error("argument " + (index + 1) + " \"" + text + "\" is not true or false");
        };
    }

    /** Argument {@code index} as true/false, or {@code defaultValue} if not given. */
    public boolean getBoolean(int index, boolean defaultValue) {
        return has(index) ? getBoolean(index) : defaultValue;
    }

    private IllegalArgumentException error(String problem) {
        return new IllegalArgumentException(
            "Auto \"" + m_autoName + "\": named command \"" + m_commandName + "\" " + problem);
    }

    @Override
    public String toString() {
        return m_commandName + m_args;
    }
}
