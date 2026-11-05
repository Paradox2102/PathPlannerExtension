package org.team2102.pathplannerext;

import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * A named command written with arguments in the PathPlanner GUI, e.g. {@code Bump(0.5, 0)}: the
 * name before the parentheses ({@code Bump}) and the comma-separated, trimmed arguments
 * ({@code "0.5"}, {@code "0"}). Shared by the command2 and command3 auto support.
 *
 * @param fullName the name as written, e.g. {@code Bump(0.5, 0)}
 * @param baseName the part before the parentheses, e.g. {@code Bump}
 * @param args     the arguments as text
 */
public record ParameterizedName(String fullName, String baseName, List<String> args) {
    /** "Name(args)": the name, then everything inside the outer parentheses. */
    private static final Pattern kPattern = Pattern.compile("^\\s*([^()]+?)\\s*\\((.*)\\)\\s*$");

    /**
     * Splits a named command's name into its base name and arguments.
     *
     * @param name the name as written in the GUI
     * @return the parts, or null if the name has no parentheses
     */
    public static ParameterizedName parse(String name) {
        Matcher matcher = kPattern.matcher(name);
        if (!matcher.matches()) {
            return null;
        }
        String argText = matcher.group(2).trim();
        List<String> args = argText.isEmpty()
            ? List.of()
            : Arrays.stream(argText.split(",", -1)).map(String::trim).toList();
        return new ParameterizedName(name, matcher.group(1), args);
    }

    /**
     * The arguments, for the command's factory.
     *
     * @param where where the command is used (an auto or path name), for error messages
     */
    public NamedCommandArgs toArgs(String where) {
        return new NamedCommandArgs(where, fullName, args);
    }
}
