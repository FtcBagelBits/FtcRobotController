package bob;

import java.io.IOException;
import java.nio.file.*;
import java.security.*;
import java.util.HexFormat;

/** Optional user-local CAD. The public build has no geometry resource. */
final class LocalModel {
    private static final String SHA="74a9b648bc3e4655885d0c766c550aec96d7a60dc28dda9f142705d0e398191c";
    static byte[] read() {
        Path file=Path.of(System.getProperty("user.home"),".bob-lab","assets","bob-v4.mesh");
        try {
            if(!Files.isRegularFile(file,LinkOption.NOFOLLOW_LINKS)||Files.size(file)!=5269776)return null;
            byte[] model=Files.readAllBytes(file);
            String digest=HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(model));
            return SHA.equals(digest)?model:null;
        } catch(IOException|NoSuchAlgorithmException|SecurityException e) {
            return null;
        }
    }
}
