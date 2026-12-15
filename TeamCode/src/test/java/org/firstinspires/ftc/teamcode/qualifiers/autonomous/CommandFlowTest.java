package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;

import org.junit.Test;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.stream.Stream;

/**
 * Regression for the 2026-12-15 robot run: the routine stalled at SOUTH because a skipped step
 * used Ivy's Command.NOOP, which never finishes, so the volley and park never ran.
 */
public class CommandFlowTest {

    private static boolean finishes(Command c, int maxLoops) {
        c.start();
        for (int i = 0; i < maxLoops && !c.done(); i++) c.execute();
        return c.done();
    }

    @Test public void ivyNoopNeverFinishesSoWeMustNotUseIt() {
        assertFalse("If this fails, Ivy changed NOOP; skip() is still correct", finishes(Command.NOOP, 20));
    }

    @Test public void skipStepsFinishInsideSequencesAndLazies() {
        assertTrue(finishes(AutoActions.skip(), 2));
        assertTrue(finishes(AutoNavigator.skip(), 2));
        // Shape of a volley attempt at the node the robot is already on: goTo = lazy(empty route).
        assertTrue(finishes(sequential(AutoActions.skip(), lazy(AutoNavigator::skip), AutoActions.skip()), 10));
        // Shape of the park after a cancelled routine: finishInFlight with nothing in flight, then park.
        assertTrue(finishes(sequential(lazy(AutoNavigator::skip), sequential(AutoActions.skip(), lazy(AutoActions::skip))), 10));
        assertTrue(finishes(sequential(AutoActions.skip(), AutoActions.waitSeconds(() -> 0)), 10));
    }

    @Test public void noAutonomousCodeUsesIvyNoop() throws IOException {
        Path dir = Paths.get("src/main/java/org/firstinspires/ftc/teamcode/qualifiers/autonomous");
        assertTrue("run from the TeamCode module: " + dir.toAbsolutePath(), Files.isDirectory(dir));
        try (Stream<Path> files = Files.list(dir)) {
            files.filter(p -> p.toString().endsWith(".java")).forEach(p -> {
                try {
                    int n = 0;
                    for (String line : Files.readAllLines(p, StandardCharsets.UTF_8)) {
                        n++;
                        String code = line.trim();
                        if (code.startsWith("*") || code.startsWith("//") || code.startsWith("/*")) continue;
                        assertFalse(p.getFileName() + ":" + n + " uses Command.NOOP (never finishes): " + code,
                                code.contains("Command.NOOP"));
                    }
                } catch (IOException e) {
                    throw new RuntimeException(e);
                }
            });
        }
    }
}
