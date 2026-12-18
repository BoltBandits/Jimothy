package virtual_robot.controller;
import javafx.application.*;
import javafx.stage.Stage;
import javafx.scene.control.*;
import virtual_robot.controller.*;
import org.firstinspires.ftc.teamcode.studentauto.*;
public class Smoke extends VirtualRobotApplication {
    public void start(Stage stage) throws Exception {
        stage.setOpacity(0);
        super.start(stage);
        ComboBox box = (ComboBox)stage.getScene().lookup("#cbxOpModes");
        if (!box.getItems().contains(FlowerRun.class)) throw new AssertionError("Missing OpMode");
        box.setValue(FlowerRun.class);
        Button b = (Button)stage.getScene().lookup("#driverButton");
        b.fire();
        new Thread(() -> {
            try {
                Thread.sleep(1200);
                Platform.runLater(b::fire);
                Thread.sleep(Integer.getInteger("flower.scenario",0)==2 ? 29000 : 39000);
                Platform.runLater(() -> { if ("STOP".equals(b.getText())) b.fire(); });
                Thread.sleep(1000);
                Platform.runLater(Platform::exit);
            } catch(Exception e) { throw new RuntimeException(e); }
        }).start();
    }
    public static void main(String[] args) { launch(args); }
}